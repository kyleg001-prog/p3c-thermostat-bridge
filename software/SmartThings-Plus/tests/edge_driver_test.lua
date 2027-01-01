-- Hub SDK doubles. Exercise the production handlers and the actual C++ wire fixture.
local count=0
local function check(x) count=count+1; assert(x,"check "..count) end
local function attr(id)
  return {ID=id,read=function() return {read=id} end,write=function(_,_,v) return {write=id,value=v} end}
end
local function same(a) return a end
local function preload(name,v) package.preload["st.zigbee."..name]=function() return v end end
preload("zcl.clusters",{Thermostat={ID=513,attributes={
  LocalTemperature=attr(0),OccupiedHeatingSetpoint=attr(18),OccupiedCoolingSetpoint=attr(17),
  ThermostatRunningState=attr(41),SystemMode=attr(28)}},FanControl={ID=514,attributes={FanMode=attr(0)}}})
preload("messages",{AddressHeader=function(...)return {...} end,ZigbeeMessageTx=same})
preload("zcl",{ZclHeader=same,ZclMessageBody=same})
preload("zcl.global_commands.read_attribute",{ReadAttribute=setmetatable({ID=0},{__call=function(_,ids)return ids end})})
preload("constants",{HUB={ADDR=0,ENDPOINT=1},HA_PROFILE_ID=260})
preload("data_types",{ZCLCommandId=same})
local caps={}
for id,names in pairs({
  temperatureMeasurement={"temperature"},thermostatMode={"thermostatMode","supportedThermostatModes"},
  thermostatHeatingSetpoint={"heatingSetpoint","heatingSetpointRange"},
  thermostatCoolingSetpoint={"coolingSetpoint","coolingSetpointRange"},
  thermostatOperatingState={"thermostatOperatingState"},refresh={},
  fanMode={"fanMode","supportedFanModes"},
  ["localtest00000.bridgeTelemetry"]={"link","sensors","stage","blowerRpm","airflow","fanSetting"},
  ["localtest00000.bridgeHistory"]={"lastFault","faultCause","recovery"}
}) do
  caps[id]={ID=id}
  for _,name in ipairs(names) do caps[id][name]=function(v,opts) return {name=name,value=v,opts=opts} end end
end
package.preload["st.capabilities"]=function()return caps end
local template
package.preload["st.zigbee"]=function()
  return function(_,t) template=t;return {run=function()end} end
end
local now=100
os.time=function()return now end
require "init"
local events,tx,fields={},{},{}
local scheduled,delay,fast
local d={profile={components={outdoor="outdoor",supply="supply"}},thread={},log={warn=function() end}}
function d:get_short_address() return 0x1234 end
function d:get_field(k) return fields[k] end
function d:set_field(k,v) fields[k]=v end
function d:send(v) tx[#tx+1]=v end
function d:send_to_component(c,v) check(c=="main"); self:send(v) end
local opts={}
function d:emit_event(e) events[e.name]=e.value;opts[e.name]=e.opts end
function d:emit_component_event(c,e) check(c=="outdoor" or c=="supply");events[c]=e.value end
function d:try_update_metadata(v) check(v.provisioning_state=="PROVISIONED") end
function d.thread:call_on_schedule(seconds,f)
  if seconds==2 then check(not fast);fast=f;return 8 end
  check(not scheduled and seconds==30); scheduled=f; return 7
end
function d.thread:cancel_timer(n)
  if n==7 then scheduled=nil elseif n==8 then fast=nil else check(n==delay);delay=nil end
end
function d.thread:call_with_delay(seconds,f) check(seconds==0.75);delay=f;return f end
local function command(c,n,args,component)
  template.capability_handlers[c][n](nil,d,{args=args or {},component=component or "main"})
end
local function report(c,a,v,ep)
  template.zigbee_handlers.attr[c][a](nil,d,{value=v},{address_header={src_endpoint={value=ep or 1}}})
end
local function receive(v,ep) report(0xfc26,0,v,ep) end
local function heat(v,c) command("thermostatHeatingSetpoint","setHeatingSetpoint",{setpoint=v},c) end
local l=template.lifecycle_handlers
l.init(nil,d); l.added(nil,d); l.doConfigure(nil,d)
check(#tx==2 and tx[1].read==0 and tx[2].address_header[6]==0xfc26 and tx[2].body.zcl_body[1]==0)
check(tx[2].address_header[3]==0x1234 and tx[2].address_header[4]==1)
receive(fixture,2);receive("BAD");receive(fixture.."0");receive(fixture:sub(1,27).."F")
heat(69);check(#tx==2 and events.link=="Init")
report(513,0,2000);report(513,0,-32768);report(513,18,2111);report(513,17,2556)
receive(fixture)
check(events.link=="Online" and events.sensors=="Live")
check(events.temperature.value==20 and events.temperature.unit=="C")
check(events.outdoor.value==-18.89 and events.supply.value==40)
check(events.blowerRpm==689 and events.airflow==469 and events.stage=="Med")
check(events.heatingSetpoint.value==21.11 and events.coolingSetpoint.value==25.56)
report(514,0,5);check(events.fanSetting=="Auto" and not template.capability_handlers.thermostatFanMode)
check(events.fanMode=="auto" and table.concat(events.supportedFanModes,",")=="auto,low,medium,high")
report(513,28,4);check(events.thermostatMode=="heat")
for bits,state in pairs({[0]="idle",[1]="heating",[5]="heating",[2]="cooling",[6]="cooling",[4]="fan only"}) do
  report(513,41,bits);check(events.thermostatOperatingState==state)
end
heat(56);local obsolete=delay
for _,v in ipairs({58,59,60,64,66,68}) do heat(v) end
obsolete();check(#tx==2)
delay();delay();check(#tx==3 and tx[3].write==18 and tx[3].value==2000 and events.heatingSetpoint.value==21.11)
command("thermostatCoolingSetpoint","setCoolingSetpoint",{setpoint=80})
command("thermostatCoolingSetpoint","setCoolingSetpoint",{setpoint=25})
check(#tx==3);delay()
check(tx[4].write==17 and tx[4].value==2500)
heat(71);obsolete=delay
command("thermostatMode","cool");check(tx[5].write==28 and tx[5].value==3)
obsolete();check(#tx==5)
command("thermostatMode","setThermostatMode",{mode="auto"});check(tx[6].value==1)
command("thermostatMode","setThermostatMode",{mode="emergency heat"})
heat(68,"outdoor");heat(81);heat(54);heat(0/0);check(#tx==6)
heat(71);obsolete=delay
now=190;receive(fixture);scheduled();obsolete();heat(68)
check(#tx==7 and events.link=="Lost" and events.sensors=="Stale")
command("fanMode","setFanMode",{fanMode="high"});check(#tx==7)
receive("B1123456798000800000000000F4")
check(events.link=="Fault" and events.stage=="N/A")
check(events.blowerRpm==0 and events.airflow==0 and events.sensors=="2/4")
check(events.outdoor.value==-18.89)
heat(69);check(#tx==7)
receive("B11234567A00000680FFFFFFFF32")
check(events.stage=="High" and events.link=="Recovering" and events.sensors=="2/4")
receive("B11234567B000006800000000001")
heat(69);delay();check(tx[8].write==18)
-- Android screenshot case: 37.2 F outdoors, absent supply, 514 RPM, 327 CFM.
receive("B11234567C025380000202014711")
check(events.sensors=="3/4" and events.supply.value==40)
d.profile.components.supply=nil
events.supply=nil
receive("B11234567D025380000202014711")
check(events.sensors=="Live" and events.outdoor.value==2.88 and events.outdoor.unit=="C")
check(events.blowerRpm==514 and events.airflow==327 and events.stage=="Low")
receive("B11234567E800006800000000005")
check(events.sensors=="2/3" and events.link=="Stale" and not events.supply)
heat(69);check(#tx==8)
receive("B11234567F80008000FFFFFFFFF1")
check(events.sensors=="0/3" and events.stage=="N/A")
local function setFan(v,c) command("fanMode","setFanMode",{fanMode=v},c) end
setFan("off");setFan("on");setFan("turbo");setFan("low","outdoor");setFan(nil)
check(#tx==8)
for i,name in ipairs({"low","medium","high","auto"}) do
  local code=({1,2,3,5})[i]
  local before=events.fanMode
  delay=nil;setFan(name)
  check(#tx==8+i and tx[8+i].write==0 and tx[8+i].value==code and not delay)
  check(events.fanMode==before)
  report(514,0,code);check(events.fanMode==name and events.fanSetting==({"Low","Med","High","Auto"})[i])
end
heat(70);obsolete=delay;now=now+5;obsolete();check(#tx==12)
heat(72);obsolete=delay;setFan("auto");obsolete();check(#tx==13 and tx[13].write==0)
heat(69);obsolete=delay;heat(54);obsolete();check(#tx==13)
heat(70);obsolete=delay;l.removed(nil,d);obsolete();check(not scheduled and #tx==13)
-- Reproduce two blocked requests during verification of 66 F. No forced
-- event until the bridge reports, even if a temperature packet arrives.
l.init(nil,d);receive(fixture)
report(513,18,1889)
local before=#tx
for _,f in ipairs({66,67,68}) do heat(f);now=now+2;delay() end
check(#tx==before+3 and tx[#tx].value==2000)
report(513,0,2000);report(513,18,-32768);report(513,18,2000,2)
check(not opts.heatingSetpoint and events.heatingSetpoint.value==18.89)
report(513,18,1889)
check(opts.heatingSetpoint.state_change and events.heatingSetpoint.value==18.89)
report(513,18,1889);check(not opts.heatingSetpoint and #tx==before+3)
heat(68);delay();report(513,18,2000);check(not opts.heatingSetpoint)
report(513,18,1889);check(not opts.heatingSetpoint)
command("thermostatCoolingSetpoint","setCoolingSetpoint",{setpoint=80});delay()
setFan("high");command("thermostatMode","cool")
before=#tx
now=now+30;scheduled()
check(#tx==before+2 and tx[before+1].read==0 and tx[before+2].address_header[6]==0xfc26)
now=now+30;scheduled();check(#tx==before+3 and tx[#tx].address_header[6]==0xfc26)
report(513,0,2200);report(514,0,5);report(513,28,4);report(513,17,2556)
check(not opts.temperature and opts.fanMode.state_change and events.fanMode=="auto")
check(opts.thermostatMode.state_change and events.thermostatMode=="heat")
check(opts.coolingSetpoint.state_change and events.coolingSetpoint.value==25.56)
setFan("low");now=now+90;report(514,0,5);check(not opts.fanMode)
before=#tx
heat(70);check(#tx==before)
receive("B11234567F80008000FFFFFFFFF1");report(513,18,1889)
check(opts.heatingSetpoint.state_change and #tx==before)
heat(71);obsolete=delay;setFan("auto");obsolete();report(513,18,1889)
check(opts.heatingSetpoint.state_change and #tx==before+1 and tx[#tx].write==0)
local priorOpts=opts.heatingSetpoint
heat(68);report(513,18,1944);check(opts.heatingSetpoint==priorOpts and events.heatingSetpoint.value==18.89)
delay();report(513,18,1889)
check(opts.heatingSetpoint.state_change and #tx==before+2)
setFan("medium");l.removed(nil,d);l.init(nil,d);report(514,0,5)
check(not opts.fanMode)
receive("B11234568180008000FFFFFFFFF8");check(events.link=="Ready")
before=#tx
heat(66);check(events.link=="Pending");delay()
fast();check(#tx==before+2 and tx[#tx].address_header[6]==0xfc26)
receive("B11234568280008000FFFFFFFFF7");check(events.link=="Verifying")
heat(67);obsolete=delay;heat(68);obsolete();delay()
receive("B11234568380008000FFFFFFFFF6")
check(events.link=="Pending" and #tx==before+3 and tx[#tx].value==2000)
-- Echoes during verification must not stop progress polling.
report(513,18,2000);fast()
check(#tx==before+4 and tx[#tx].address_header[6]==0xfc26 and events.heatingSetpoint.value==18.89)
receive("B11234568480008000FFFFFFFFF8");check(events.link=="Pending")
now=now+4
receive("B11234568580008000FFFFFFFFF7");check(events.link=="Verifying")
receive("B11234568680008000FFFFFFFFF8");check(events.link=="Ready")
check(#tx==before+5 and tx[#tx].read==0)
report(513,18,2000);fast();check(#tx==before+5 and not opts.heatingSetpoint)
heat(67);delay();report(513,18,1944);now=now+4
receive("B11234568780008000FFFFFFFFF2");check(events.link=="Recovering")
receive("B11234568880008000FFFFFFFFF8");check(events.link=="Ready" and tx[#tx].read==0)
report(513,18,2000);check(opts.heatingSetpoint.state_change)
before=#tx;fast();check(#tx==before)
check(events.lastFault=="N/A" and events.recovery=="N/A")
local function hist(stamp,tail) receive("B2"..stamp.."80008000FFFFFFFFF8"..tail) end
hist("12345689","0000")
check(events.lastFault=="None" and events.recovery=="None")
hist("12345690","8500")
check(events.lastFault=="F8 P5" and events.faultCause=="Expired" and events.recovery=="Unknown")
hist("12345691","2532")
check(events.lastFault=="F2 P5" and events.faultCause=="Overlap" and events.recovery=="5m reset")
for _,tail in ipairs({"A000","1800","0012","1110","2071","2305","253","20000","zzzz"}) do
  hist("12345692",tail)
  check(events.lastFault=="F2 P5" and events.recovery=="5m reset")
end
hist("12345692","3601")
check(events.recovery=="Backoff" and events.faultCause=="Timeout")
hist("12345693","7504")
check(events.recovery=="Locked" and events.faultCause=="Mismatch")
hist("12345694","2553")
check(events.recovery=="Watch" and events.faultCause=="RX reset" and events.link=="Ready")
hist("12345695","8502")
check(events.lastFault=="F8 P5" and events.faultCause=="Expired" and events.recovery=="5m reset")
check(#tx==before)
l.removed(nil,d)
check(not fast and not scheduled)
print("PASS: "..count.." optional Edge assertions including firmware fixture")
