
--normalized sigmoid function for new_throttle function by JPG_18, some of script by SwitchPro and Ustahl

-- [THROTTLE_LUA]
-- THROTTLE_GAMMA=1.1 ; Defaults to 1.1 if not specified.
-- THROTTLE_SLOPE=2.5 ; Defaults to 2.5 if not specified.
-- IDLE_RPM=950 ; Defaults to 1000 if not specified.
-- IDLE_TYPE=0 ; 0=Cable Throttle, 1=Drive by Wire. Defaults to 0 if not specified. Also THROTTLE_TYPE
---------------------------------------------------------------------------------------------------

-- Get the redline RPM for calculations and coast torque for mode 1 --
local data = ac.accessCarPhysics()
local engine_ini = ac.INIConfig.carData(0, "engine.ini")
local redline = engine_ini:get("ENGINE_DATA", "LIMITER", 10000)
----------------------------------------------------------------------

-- Get coast values for idle model --
local idle_RPM = engine_ini:get("ENGINE_DATA", "MINIMUM", 1000)
local coast_RPM = engine_ini:get("COAST_REF", "RPM", 10000)
local coast_torque_ref = engine_ini:get("COAST_REF", "TORQUE", 80)
-----------------------------------

-- Load the power.lut (for idle model) -- note: this is quite risky and will not work properly in numerous situations. Usually error will be small though
local power_lut = engine_ini:get("HEADER", "POWER_CURVE", "")
local WOT_TORQUE = ac.DataLUT11.carData(0, power_lut)
-----------------------------------------

-- Custom parameters --
local gamma = engine_ini:get("THROTTLE_LUA", "THROTTLE_GAMMA", 1.1) -- Throttle gamma
local slope = engine_ini:get("THROTTLE_LUA", "THROTTLE_SLOPE", 2.5) -- Torque mode
local idle_type = engine_ini:get("THROTTLE_LUA", "IDLE_TYPE", engine_ini:get("THROTTLE_LUA", "THROTTLE_TYPE", 0)) -- Idle type (0 = cable, 1 = dbw)
local new_idle = engine_ini:get("THROTTLE_LUA", "IDLE_RPM", idle_RPM) -- New idle RPM
-------------------------------------------------

local enableScript = true

-- Declarations/Initializations --
local isIdleInitialized = false
local idle_model_throttle
local idle_model_trqReq

local netTorqueRequest
----------------------

local function calculateTorqueReq(throttle, rpm) -- calculates the torque request per driver throttle and rpm
    local new_throttle=1.0;
    if(rpm>0) then
        new_throttle = ((2/(1+(math.exp(-((redline/rpm)^gamma)*slope*throttle)))-1))/((2/(1+(math.exp(-((redline/rpm)^gamma)*slope*1)))-1))
    end

    return new_throttle
end

local function atanh(x) --helper fxn
    return 0.5 * math.log((1.0 + x) / (1.0 - x));
end

local function calculateTorqueInv(trqReq, rpm) --calculates the inverse of the throttle model - gets driver throttle from torque request
    if(trqReq and rpm) then
    local firstTerm = 2.0/(slope*(redline/rpm)^gamma)
    local secondTerm = atanh(trqReq*math.tanh((slope*(redline/rpm)^gamma)/2.0))
    return firstTerm*secondTerm
    else
        return 0.0
    end
end

local function calculateIdleTrqReq(new_idle_RPM) --calculates the torque request for idle
  local brkTrq = -(new_idle_RPM-idle_RPM)*(coast_torque_ref/(coast_RPM-idle_RPM))
  local engTrq = WOT_TORQUE:get(new_idle_RPM)
  return brkTrq/(brkTrq-engTrq)
end

local function _idleModelSetup()
    idle_model_trqReq = calculateIdleTrqReq(new_idle)
    idle_model_throttle = calculateTorqueInv(idle_model_trqReq,new_idle);
    isIdleInitialized = true
end

function script.update(dt)
    if(enableScript) then
    if not isIdleInitialized then _idleModelSetup() end

    local usedGas = data.gas;

    if(math.abs(car.gas - usedGas) > 0.1) then -- this is compensating for autoblip not being in data.gas. Should instead probably just rewrite autoblip code
        usedGas = car.gas
    end

    if idle_type == 0 then
        usedGas = usedGas*(1.0-idle_model_throttle) + idle_model_throttle;

    elseif idle_type == 1 then
        usedGas = math.max(usedGas,idle_model_throttle);
    end

    netTorqueRequest = calculateTorqueReq(usedGas, data.rpm)

    --ac.log("Idle Throttle Pedal",idle_model_throttle);
    --ac.log("Idle Throttle Torque",idle_model_trqReq);
    --ac.log("Net Throttle",usedGas);
    --ac.log("Torque Request",netTorqueRequest);
   
    ac.overrideGasInput(netTorqueRequest)

    end
    
end

---------------------------------------------------------------------------------------------------
-- Quick steering rack: setup value is turns lock-to-lock x10 (32 = stock M3, 27 = Z3 rack).
-- The rack is emulated by scaling the steering input; the front wheels stop at the same angle.
local RACK_STOCK = 32
local rackOutput = nil

local function toNumber(r)
    if r == nil then return nil end
    if type(r) == "number" then return r end
    local ok, value = pcall(function() return r.value end)
    if ok and type(value) == "number" then return value end
    ok, value = pcall(function() return r() end)
    if ok then return tonumber(value) end
    return nil
end

local function readRack()
    for _, id in ipairs({ "CUSTOM_SCRIPT_ITEM_0", "RACK" }) do
        local ok, value = pcall(function() return toNumber(ac.getScriptSetupValue(id)) end)
        if ok and value ~= nil then return value end
    end
    return RACK_STOCK
end

local function updateRack()
    local turns = math.max(27, math.min(RACK_STOCK, readRack()))
    local ratio = RACK_STOCK / turns
    ac.debug("rack turns x10", turns)
    local input = data.steer
    -- skip if the value was not refreshed since our last write, so it is never scaled twice
    if ratio == 1 or input == rackOutput then return end
    rackOutput = math.max(-1, math.min(1, input * ratio))
    data.steer = rackOutput
end

local baseUpdate = script.update
function script.update(dt)
    updateRack()
    baseUpdate(dt)
end

---------------------------------------------------------------------------------------------------
-- Dogbox gear sets: the car always has 6 gears (drivetrain.ini COUNT), so with a 5-speed ZF set
-- selected 6th is locked out here. In setup.ini its ratio equals 5th, so it gives nothing anyway.
-- The set is recognised by its first gear ratio (INTERNAL_GEAR_2): keep in sync with setup.ini.
local FIRST_GEARS_5_SPEED = { 2.940, 3.140 } -- ZF short, ZF medium (Getrag 420G is 3.143)
local GEAR_NEUTRAL, GEAR_5TH = 1, 6          -- physics indices: 0 = R, 1 = N, 2 = 1st

local function isFiveSpeed()
    local ok, first = pcall(function() return toNumber(ac.getSetupValue("INTERNAL_GEAR_2")) end)
    ac.debug("gear set 1st ratio", ok and first or "unknown")
    if not ok or first == nil then return false end
    for _, ratio in ipairs(FIRST_GEARS_5_SPEED) do
        if math.abs(first - ratio) < 0.001 then return true end
    end
    return false
end

local function updateGearLock()
    local fiveSpeed = isFiveSpeed()
    ac.debug("5-speed gearbox", fiveSpeed)
    if not fiveSpeed then return end
    -- paddles / sequential: ignore upshifts from 5th
    if data.gearUp and data.gear >= GEAR_5TH then data.gearUp = false end
    -- H-shifter: the 6th slot does not exist, stay in neutral
    if data.requestedGearIndex > GEAR_5TH then data.requestedGearIndex = GEAR_NEUTRAL end
end

local rackUpdate = script.update
function script.update(dt)
    updateGearLock()
    rackUpdate(dt)
end

---------------------------------------------------------------------------------------------------
-- Setup menu items with readable names (setup.ini CUSTOM_SCRIPT_ITEM_1..14). Each item stores the
-- number of the chosen line of its .lut. The script sends the difference from the standard value,
-- and ctrl_*.ini adds the standard value back, so 0 (no script, no item) is always the standard car.
local G = 9.80665
local FRONT_SPRING = { 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 8.5, 9.0, 9.5, 10.0, 10.5, 11.0, 11.5, 12.0, 12.5, 13.0, 13.5, 14.0 } -- kg/mm
local HEIGHT = { -20, -18, -16, -14, -12, -10, -8, -6, -4, -2, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20 } -- mm
local BAR_FRONT = { 17860, 19500, 31840, 36920, 42830, 56440 } -- N/m, scaled by diameter^4 from 23 mm = 19500
local BAR_REAR = { 6820, 8470, 9100, 10400, 15230, 20860, 21570 } -- N/m, scaled by diameter^4 from 20 mm = 10400
-- toe-in per wheel in mm on a 17" rim (431.8 mm); minus = toe-out
local TOE_FRONT = { -3, -2.8, -2.6, -2.4, -2.2, -2, -1.8, -1.6, -1.4, -1.2, -1, -0.8, -0.6, -0.4, -0.2, 0, 0.2, 0.4, 0.6, 0.8, 1, 1.2, 1.4, 1.6, 1.8, 2, 2.2, 2.4, 2.6, 2.8, 3 }
local TOE_REAR = { -1, -0.9, -0.8, -0.7, -0.6, -0.5, -0.4, -0.3, -0.2, -0.1, 0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9, 3, 3.1, 3.2, 3.3, 3.4, 3.5, 3.6, 3.7, 3.8, 3.9, 4 }
local REBOUND = { 0, 1, 2, 3 } -- front Koni knob, 1 click = half a turn, forces are in ctrl_damp_*.ini
local MENU = { -- setup ID, table, standard value, slider units per table unit
    { "SPRING_LF", FRONT_SPRING, 8, G }, { "SPRING_RF", FRONT_SPRING, 8, G },
    { "HEIGHT_LF", HEIGHT, 0, 9.75 }, { "HEIGHT_RF", HEIGHT, 0, 9.75 },
    { "HEIGHT_LR", HEIGHT, 0, 6.75 }, { "HEIGHT_RR", HEIGHT, 0, 6.75 },
    { "BAR_FRONT", BAR_FRONT, 42830, 1 }, { "BAR_REAR", BAR_REAR, 21570, 1 },
    { "TOE_LF", TOE_FRONT, -0.6, -26.651 }, { "TOE_RF", TOE_FRONT, -0.6, -26.651 },
    { "TOE_LR", TOE_REAR, 0.9, -114.007 }, { "TOE_RR", TOE_REAR, 0.9, -114.007 },
    { "REBOUND_LF", REBOUND, 0, 1 }, { "REBOUND_RF", REBOUND, 0, 1 },
}
local FRONT_PRELOAD = 403.3 -- front spring compression at height 0 with 8 kg/mm, height slider units

local springPreload = { 0, 0 }

local function updateMenu()
    for i, item in ipairs(MENU) do
        local ok, index = pcall(function() return toNumber(ac.getScriptSetupValue(item[1])) end)
        local value = ok and index and item[2][math.floor(index + 0.5) + 1] or item[3]
        data.controllerInputs[i - 1] = (value - item[3]) * item[4]
        ac.debug("setup " .. item[1], value)
        -- a softer front spring needs more preload to keep the same ride height
        if i <= 2 then springPreload[i] = FRONT_PRELOAD * (item[3] / value - 1) end
        if i == 3 or i == 4 then data.controllerInputs[i - 1] = data.controllerInputs[i - 1] + springPreload[i - 2] end
    end
end

local menuUpdate = script.update
function script.update(dt)
    updateMenu()
    menuUpdate(dt)
end
