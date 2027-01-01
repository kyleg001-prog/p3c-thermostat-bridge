-- Decode one length-stripped ZCL CharacterString, never individual partial updates.
local M = {cluster = 0xFC26, attr = 0}
local links = {[0]="Init", "Online", "Retry", "Paused", "Fault", "Stale"}
local controls = {[2]="Recovering",[6]="Pending",[7]="Verifying",[8]="Ready"}
local heat = {[0]="Off", "Low", "Med", "High", [15]="N/A"}
local function temp(v)
  if v == 0x8000 then return nil end
  if v >= 0x8000 then v = v - 65536 end
  if v < -640 or v > 4000 or v == -1 then return nil end
  return math.floor((v / 16 - 32) * 500 / 9 + 0.5) / 100
end
local faults={"Address","Bus","Timeout","Refused","Bad row","Transport","Mismatch","Expired","Radio"}
local causes={"Duplicate","Discovery","Overlap","Response","RX reset","Echo"}
local routes={[0]="Unknown","Backoff","5m reset","Watch","Locked"}
function M.decode(s)
  if type(s)~="string" then return end
  local b2=#s==32 and s:match("^B2%x+$")
  if not b2 and not (#s==28 and s:match("^B1%x+$")) then return end
  local function hex(i,n) return tonumber(s:sub(i,i+n-1),16) end
  local v = {stamp=hex(3,8), outdoor=temp(hex(11,4)), supply=temp(hex(15,4)),
             rpm=hex(19,4), cfm=hex(23,4), stage=heat[hex(27,1)], link=links[hex(28,1)]}
  local code=hex(28,1)
  v.control=controls[code]
  if code>=6 and v.control then v.link="Online" end
  if not v.stage or not v.link then return end
  if v.rpm == 65535 then v.rpm=nil end
  if v.cfm == 65535 then v.cfm=nil end
  if b2 then
    local f,p,c,r=hex(29,1),hex(30,1),hex(31,1),hex(32,1)
    if f>9 or p>7 or c>6 or r>4 or (f~=2 and c~=0) or (f==0 and p+c+r~=0) then return end
    v.lastFault=f==0 and "None" or string.format("F%d P%d",f,p)
    v.faultCause=causes[c] or faults[f] or "None"
    v.recovery=f==0 and "None" or routes[r]
  else
    v.lastFault,v.faultCause,v.recovery="N/A","N/A","N/A"
  end
  return v
end
return M
