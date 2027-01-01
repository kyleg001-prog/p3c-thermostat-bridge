local ZigbeeDriver = require "st.zigbee"
local caps = require "st.capabilities"
local clusters = require "st.zigbee.zcl.clusters"
local zb = require "st.zigbee.messages"
local zcl = require "st.zigbee.zcl"
local read = require "st.zigbee.zcl.global_commands.read_attribute"
local const = require "st.zigbee.constants"
local types = require "st.zigbee.data_types"
local codec = require "telemetry"
local extra = assert(caps["localtest00000.bridgeTelemetry"])
local history = assert(caps["localtest00000.bridgeHistory"])
local T, F = clusters.Thermostat, clusters.FanControl
local A = T.attributes
local modes = {[0]="off",[1]="auto",[3]="cool",[4]="heat"}
local fan = {[1]="low",[2]="medium",[3]="high",[5]="auto"}
local fanLabel = {[1]="Low",[2]="Med",[3]="High",[4]="On",[5]="Auto"}
local key = "bridge-diagnostics"
local function show(device,s,value)
  if s.display~=value then
    s.display=value
    device:emit_event(extra.link(value))
  end
end
-- Only the four writable attributes are tracked. Their IDs are distinct.
-- FanMode shares ID 0 with LocalTemperature, which never consumes an intent.
local function remember(device,cmd,attr,value)
  local s=device:get_field(key)
  if s and cmd.component=="main" then
    s.requests[attr.ID]={value=value,at=os.time()}
  end
end
local function correction(device,attr,value)
  local s=device:get_field(key)
  local req=s and attr and s.requests[attr.ID]
  if not req then return end
  s.requests[attr.ID]=nil
  local age=os.time()-req.at
  if age>=0 and age<90 and req.value~=value then
    -- Reassert even an unchanged wall value after an optimistic app edit.
    return {state_change=true}
  end
end
local function cancelSlider(device,s)
  if not s or not s.slider then return end
  local old=s.slider
  s.slider=nil
  s.requests[old.id]={value=old.value,at=os.time()}
  if old.timer then device.thread:cancel_timer(old.timer) end
end
local function poll(device)
  -- Explicit endpoint 1 also works when the hub cached the original simple descriptor.
  local body=read.ReadAttribute({codec.attr})
  local hdr=zcl.ZclHeader({cmd=types.ZCLCommandId(read.ReadAttribute.ID)})
  device:send(zb.ZigbeeMessageTx({
    address_header=zb.AddressHeader(const.HUB.ADDR,const.HUB.ENDPOINT,
      device:get_short_address(),1,const.HA_PROFILE_ID,codec.cluster),
    body=zcl.ZclMessageBody({zcl_header=hdr,zcl_body=body})
  }))
end
local function refresh(_,device)
  -- Any coordinator read on the standard cluster requests a full fresh report cycle.
  device:send_to_component("main",A.LocalTemperature:read(device))
  poll(device)
end
local function start(driver,device)
  if device:get_field(key) then return end
  local s={seen=os.time(),requests={}}
  device:set_field(key,s)
  local hidden={visibility={displayed=false}}
  device:emit_event(caps.thermostatMode.supportedThermostatModes({"off","heat","cool","auto"},hidden))
  device:emit_event(caps.fanMode.supportedFanModes({"auto","low","medium","high"},hidden))
  device:emit_event(caps.thermostatHeatingSetpoint.heatingSetpointRange({value={minimum=55,maximum=80},unit="F"},hidden))
  device:emit_event(caps.thermostatCoolingSetpoint.coolingSetpointRange({value={minimum=65,maximum=85},unit="F"},hidden))
  show(device,s,"Init")
  device:emit_event(extra.sensors("Init"))
  s.timer=device.thread:call_on_schedule(30,function()
    if os.time()-s.seen>=90 and s.link~="Lost" then
      cancelSlider(device,s)
      s.link="Lost"
      show(device,s,s.link)
      device:emit_event(extra.sensors("Stale"))
    end
    -- At most one extra read per unresolved batch. Never read a writable
    -- attribute from the Zigbee cache or resend the control.
    local ask=false
    for id,req in pairs(s.requests) do
      local age=os.time()-req.at
      if age<0 or age>=90 then
        s.requests[id]=nil
      elseif age>=15 and not req.asked and s.link=="Online" then
        req.asked=true
        ask=true
      end
    end
    if ask then refresh(driver,device) else poll(device) end
  end,"bridge-telemetry")
  -- During edits read only the in-memory diagnostics cache. The bridge
  -- suspends standard reports until it has verified the final target.
  s.fast=device.thread:call_on_schedule(2,function()
    if device:get_field(key)==s and s.watch and os.time()<s.watch and
        (s.settling or next(s.requests) or s.display=="Pending" or s.display=="Verifying") then
      poll(device)
    end
  end,"control-progress")
  refresh(driver,device)
end
local function stop(_,device)
  local s=device:get_field(key)
  cancelSlider(device,s)
  if s and s.timer then device.thread:cancel_timer(s.timer) end
  if s and s.fast then device.thread:cancel_timer(s.fast) end
  device:set_field(key,nil)
end
local function temp(value)
  return caps.temperatureMeasurement.temperature({value=value,unit="C"})
end
local function diagnostics(_,device,value,rx)
  if not rx or rx.address_header.src_endpoint.value~=1 then return end
  local s=device:get_field(key)
  local v=codec.decode(value.value)
  if not s or not v or s.stamp==v.stamp then return end
  s.stamp,s.seen,s.link=v.stamp,os.time(),v.link
  if v.control=="Ready" or v.control=="Verifying" or v.control=="Pending" then
    s.progress=true
  end
  -- A writable attribute can echo before the wall has accepted the edit.
  -- Wait past the cache update interval, then request one reconciled report.
  local settling=s.settling
  if settling and v.link=="Online" and not s.slider and
      v.control~="Pending" and v.control~="Verifying" then
    if os.time()-settling>=3 then
      s.settling=nil
      if s.deferred then
        s.deferred=nil
        device:send_to_component("main",A.LocalTemperature:read(device))
      end
    end
  end
  if v.link~="Online" then cancelSlider(device,s) end
  if v.link~="Online" or (not s.slider and
      (not s.settling or v.control=="Pending" or v.control=="Verifying")) then
    show(device,s,v.control or v.link)
  end
  -- Count only displayed readings. Zero RPM and zero CFM are valid.
  local components=device.profile.components
  local have=(v.rpm and 1 or 0)+(v.cfm and 1 or 0)
  local total=2
  -- Older hub capability caches can temporarily lack the added attributes.
  for _,id in ipairs({"lastFault","faultCause","recovery"}) do
    if s[id]~=v[id] then
      local ok=pcall(function()
        device:emit_event(history[id](v[id]))
      end)
      if ok then s[id]=v[id]
      elseif not s.warned then
        s.warned=true
        device.log.warn("Bridge history attributes unavailable on this hub")
      end
    end
  end
  device:emit_event(extra.stage(v.stage))
  if v.rpm then device:emit_event(extra.blowerRpm(v.rpm)) end
  if v.cfm then device:emit_event(extra.airflow(v.cfm)) end
  for _,id in ipairs({"outdoor","supply"}) do
    if components[id] then
      total=total+1
      if v[id] then
        have=have+1
        device:emit_component_event(components[id],temp(v[id]))
      end
    end
  end
  device:emit_event(extra.sensors(have==total and "Live" or have.."/"..total))
end
local function standard(event,attr)
  return function(_,device,v,rx)
    if not rx or rx.address_header.src_endpoint.value~=1 then return end
    local s=device:get_field(key)
    if attr and s and s.slider and s.slider.id==attr.ID then return end
    if v.value > -32768 and v.value < 32768 then
      if attr and s and s.settling and s.requests[attr.ID] then
        s.deferred=true
        return
      end
      device:emit_event(event({value=v.value/100,unit="C"},correction(device,attr,v.value)))
    end
  end
end
local function running(_,device,v)
  local bits=v.value
  if bits<0 or bits>127 then return end
  local state=bits & 9 ~= 0 and "heating" or bits & 18 ~= 0 and "cooling"
    or bits & 100 ~= 0 and "fan only" or "idle"
  device:emit_event(caps.thermostatOperatingState.thermostatOperatingState(state))
end
local function available(device,cmd)
  -- Do not operate on the old simulator (same basic ID) or an unresponsive bridge.
  local s=device:get_field(key)
  if cmd.component~="main" or not s or s.link~="Online" or os.time()-s.seen>=90 then
    device.log.warn("Waiting for fresh bridge status. Command discarded.")
    return nil
  end
  return s
end
local function send(device,cmd,attr,value)
  remember(device,cmd,attr,value)
  local s=available(device,cmd)
  if not s then return end
  cancelSlider(device,s)
  s.watch=os.time()+35
  if s.progress and (attr==A.OccupiedHeatingSetpoint or attr==A.OccupiedCoolingSetpoint) then
    s.settling=os.time()
  end
  show(device,s,"Pending")
  device:send_to_component("main",attr:write(device,value))
  -- The Zigbee cache can reflect a request before wall verification.
  -- Let the bridge report the reconciled values. Never replay a write.
end
local function setpoint(attr,low,high)
  return function(_,device,cmd)
    local s=available(device,cmd)
    cancelSlider(device,s)
    local x=cmd.args.setpoint
    if type(x)~="number" or x~=x then return end
    -- As in the generic driver, the two supported unit ranges never overlap.
    local f=x>=40 and x or x*1.8+32
    f=math.floor(f+0.5)
    if f<low or f>high then return end
    local raw=math.floor((f-32)*500/9+0.5)
    if not s then
      remember(device,cmd,attr,raw)
      return
    end
    -- Ignore the previous intent for this slider while the new one settles.
    s.requests[attr.ID]=nil
    -- One pending intent per device. A later control supersedes it.
    local pending={at=os.time(),id=attr.ID,value=raw}
    s.slider=pending
    show(device,s,"Pending")
    pending.timer=device.thread:call_with_delay(0.75,function()
      if device:get_field(key)~=s or s.slider~=pending then return end
      s.slider=nil
      local age=os.time()-pending.at
      if age<0 or age>2 then
        remember(device,cmd,attr,raw)
        return
      end
      send(device,cmd,attr,raw)
    end)
    if not pending.timer then cancelSlider(device,s);show(device,s,"Retry") end
  end
end
local function mode(_,device,cmd)
  for code,name in pairs(modes) do
    if name==cmd.args.mode then return send(device,cmd,A.SystemMode,code) end
  end
end
local function setFan(_,device,cmd)
  for code,name in pairs(fan) do
    if name==cmd.args.fanMode then return send(device,cmd,F.attributes.FanMode,code) end
  end
end
local modeCommands={setThermostatMode=mode}
for code,name in pairs(modes) do
  modeCommands[name]=function(_,device,cmd) send(device,cmd,A.SystemMode,code) end
end
local template={
  supported_capabilities={caps.temperatureMeasurement,caps.thermostatOperatingState,
    caps.thermostatHeatingSetpoint,caps.thermostatCoolingSetpoint,caps.thermostatMode,caps.fanMode,extra,history,caps.refresh},
  lifecycle_handlers={init=start,added=start,removed=stop,
    doConfigure=function(driver,device)
      start(driver,device)
      device:try_update_metadata({provisioning_state="PROVISIONED"})
    end},
  zigbee_handlers={attr={
    [T.ID]={
      [A.LocalTemperature.ID]=standard(caps.temperatureMeasurement.temperature),
      [A.OccupiedHeatingSetpoint.ID]=standard(caps.thermostatHeatingSetpoint.heatingSetpoint,A.OccupiedHeatingSetpoint),
      [A.OccupiedCoolingSetpoint.ID]=standard(caps.thermostatCoolingSetpoint.coolingSetpoint,A.OccupiedCoolingSetpoint),
      [A.ThermostatRunningState.ID]=running,
      [A.SystemMode.ID]=function(_,device,v,rx)
        if not rx or rx.address_header.src_endpoint.value~=1 then return end
        if modes[v.value] then device:emit_event(caps.thermostatMode.thermostatMode(modes[v.value],correction(device,A.SystemMode,v.value))) end
      end
    },
    [F.ID]={[F.attributes.FanMode.ID]=function(_,device,v,rx)
      if not rx or rx.address_header.src_endpoint.value~=1 then return end
      if fanLabel[v.value] then device:emit_event(extra.fanSetting(fanLabel[v.value])) end
      if fan[v.value] then device:emit_event(caps.fanMode.fanMode(fan[v.value],correction(device,F.attributes.FanMode,v.value))) end
    end},
    [codec.cluster]={[codec.attr]=diagnostics}
  }},
  capability_handlers={
    [caps.refresh.ID]={refresh=refresh},
    [caps.fanMode.ID]={setFanMode=setFan},
    [caps.thermostatHeatingSetpoint.ID]={setHeatingSetpoint=setpoint(A.OccupiedHeatingSetpoint,55,80)},
    [caps.thermostatCoolingSetpoint.ID]={setCoolingSetpoint=setpoint(A.OccupiedCoolingSetpoint,65,85)},
    [caps.thermostatMode.ID]=modeCommands
  },
  health_check=false
}
ZigbeeDriver("thermostat-plus",template):run()
