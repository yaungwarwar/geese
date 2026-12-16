--[[
 Geese Team: factory patrol failsafe flight mode (ArduCopter 4.6+ with scripting)

 Registers a real flight mode "GEESE" (number 101) and watches the patrol (AUTO):
   * smoke alarm      -> GEESE: fly to the spot, circle it, take photos, then resume the patrol (AUTO)
                         or return to the port if the battery is too low for more patrolling
   * battery forecast -> GEESE: climb above the tanks, fly to the port, LAND
                         (triggered when the remaining capacity only just covers the trip home + reserve)
 Link loss and GPS/EKF errors are left to ArduPilot's own failsafes (FS_GCS_ENABLE, FS_EKF_ACTION).
 If the operator selects any other mode, this script stops steering immediately.

 Smoke alarm inputs (any of them):
   GEESE_SMOKE = 1          smoke at the drone's current position
   GEESE_SMOKE = 2          smoke at GEESE_SPOT_N / GEESE_SPOT_E (metres north / east of the port)
   RCx_OPTION  = 300        switch high = smoke at the drone's current position (Scripting1)
 A companion computer (e.g. YOLO smoke detection) raises the alarm by setting these parameters over MAVLink.
 An alarm that arrives during an inspection waits until the patrol resumes; during a battery return it is
 ignored (with a message). Alarms are cleared on disarm.
--]]

local MODE_GEESE = 101
local MODE_AUTO, MODE_LAND = 3, 9
local AUX_SMOKE = 300            -- RCx_OPTION 300 = Scripting1
local UPDATE_MS = 100
local MAV_INFO, MAV_WARNING, MAV_CRITICAL = 6, 4, 2

-- ---------------------------------------------------------------- parameters
local PARAM_KEY = 73
assert(param:add_table(PARAM_KEY, "GEESE_", 12), "GEESE: could not add param table")
local function add(idx, name, default)
    assert(param:add_param(PARAM_KEY, idx, name, default), "GEESE: could not add " .. name)
    return Parameter("GEESE_" .. name)
end
local P_ENABLE   = add(1, "ENABLE", 1)     -- 0 = script does nothing (to compare with stock failsafes)
local P_SMOKE    = add(2, "SMOKE", 0)      -- alarm input, see above; reset to 0 when handled
local P_SPOT_N   = add(3, "SPOT_N", 0)     -- m north of the port
local P_SPOT_E   = add(4, "SPOT_E", 0)     -- m east of the port
local P_RADIUS   = add(5, "RADIUS", 15)    -- m, circle radius around the smoke spot
local P_LAPS     = add(6, "LAPS", 2)       -- laps around the spot
local P_INSP_ALT = add(7, "INSP_ALT", 25)  -- m above the port while inspecting
local P_RTN_ALT  = add(8, "RTN_ALT", 35)   -- m above the port when returning (above the tanks)
local P_RESERVE  = add(9, "RESERVE", 20)   -- % of the battery that must be left after landing
local P_MARGIN   = add(10, "MARGIN", 1.3)  -- safety factor on the energy needed to get home
local P_PHOTOS   = add(11, "PHOTOS", 8)    -- photos per lap
local P_ORB_SPD  = add(12, "ORB_SPD", 3)   -- m/s along the circle

-- speeds for the "time to get home" forecast, in m/s and m.
-- ArduPilot 4.8 uses metre parameters (WPNAV_SPD, LAND_SPD_MS, ...); 4.6/4.7 use cm (WPNAV_SPEED, ...).
local function param_m(new_name, old_name_cm, default)
    local v = param:get(new_name)
    if v then return v end
    v = param:get(old_name_cm)
    if v then return v * 0.01 end
    return default
end
local nav = {}
local function read_nav_params()
    nav.speed    = math.max(param_m("WPNAV_SPD", "WPNAV_SPEED", 10), 0.5)
    nav.speed_up = math.max(param_m("WPNAV_SPD_UP", "WPNAV_SPEED_UP", 2.5), 0.2)
    nav.speed_dn = math.max(param_m("WPNAV_SPD_DN", "WPNAV_SPEED_DN", 1.5), 0.2)
    nav.land_spd = math.max(param_m("LAND_SPD_MS", "LAND_SPEED", 0.5), 0.1)
    nav.land_low = param_m("LAND_ALT_LOW_M", "LAND_ALT_LOW", 10)
end
read_nav_params()
local last_nav_read_ms = 0

local mode_state = assert(vehicle:register_custom_mode(MODE_GEESE, "Geese", "GEES"), "GEESE: mode register failed")
mode_state:allow_entry(true)

-- ---------------------------------------------------------------- state
local PH = { IDLE = 0, GOTO = 1, ORBIT = 2, CLIMB = 3, RETURN = 4 }
local PH_NAME = { [0] = "IDLE", "GOTO", "ORBIT", "CLIMB", "RETURN" }
local phase = PH.IDLE
local reason = ""
local spot = nil          -- Location of the smoke
local theta = 0           -- rad, angle on the circle (0 = north of the spot)
local turned = 0          -- rad turned so far
local next_photo = 0      -- rad at which the next photo is due
local photos = 0
local returning = false   -- latched until disarm: never go back to patrolling after a battery return
local last_switch = 0
local last_report_ms = 0

-- battery forecast
local rate = nil          -- mAh per second while flying (smoothed)
local last_mah, last_mah_ms = nil, nil
local need_mah, left_mah = 0, 0

local function say(sev, text) gcs:send_text(sev, "GEESE: " .. text) end

local function reset()
    phase, reason, spot, returning = PH.IDLE, "", nil, false
    rate, last_mah, last_mah_ms = nil, nil, nil
end

-- ---------------------------------------------------------------- helpers
local function rel_alt(loc)
    -- altitude above home in metres
    local home = ahrs:get_home()
    return (loc:alt() - home:alt()) * 0.01
end

local function location_at(north, east, alt_above_home)
    local loc = ahrs:get_home():copy()
    loc:offset(north, east)
    loc:alt(ahrs:get_home():alt() + math.floor(alt_above_home * 100))
    return loc
end

-- Steering. Lua custom modes only follow VELOCITY targets: in ArduPilot (4.8-dev and master, Dec 2026)
-- vehicle:set_target_pos_NED()/set_target_location() write into the stock GUIDED mode object, while a custom
-- mode is a separate GUIDED instance that stays in velocity control, so position targets are ignored
-- (they return true but the drone does not move). So we run our own position controller here.
-- Reported: https://github.com/ArduPilot/ardupilot/issues/35708
local MAX_ACC = 1.5      -- m/s/s: slow down in time before the target
local KP = 0.8           -- 1/s: velocity per metre of error
local last_yaw = nil

local function ned_of(loc)
    local v = loc:get_vector_from_origin_NEU_m()
    if not v then return nil end
    return v:x(), v:y(), -v:z()
end

local function fly_to(loc, yaw_deg, ff_n, ff_e)
    -- fly towards loc (Location); optional yaw (deg, nose direction) and feed-forward velocity (m/s).
    -- returns the horizontal distance to loc, or nil if the position is unknown
    local tn, te, td = ned_of(loc)
    local cur = ahrs:get_relative_position_NED_origin()
    if not tn or not cur then return nil end
    local dn, de, dd = tn - cur:x(), te - cur:y(), td - cur:z()
    local dist = math.sqrt(dn * dn + de * de)
    local speed = math.min(nav.speed, math.sqrt(2 * MAX_ACC * dist), KP * dist)
    local vn, ve = 0, 0
    if dist > 0.05 then
        vn, ve = dn / dist * speed, de / dist * speed
    end
    vn, ve = vn + (ff_n or 0), ve + (ff_e or 0)
    local vd = math.max(-nav.speed_up, math.min(nav.speed_dn, KP * dd))
    local vel = Vector3f()
    vel:x(vn); vel:y(ve); vel:z(vd)
    if not yaw_deg then
        -- nose along the direction of travel, keep the last heading when (almost) stopped
        if vn * vn + ve * ve > 1.0 then
            last_yaw = math.deg(math.atan(ve, vn))
        end
        yaw_deg = last_yaw
    end
    if yaw_deg then
        vehicle:set_target_velaccel_NED(vel, Vector3f(), true, yaw_deg, false, 0, false)
    else
        vehicle:set_target_velaccel_NED(vel, Vector3f(), false, 0, false, 0, false)
    end
    return dist
end

local function wrap360(deg) return (deg % 360 + 360) % 360 end

-- ---------------------------------------------------------------- battery forecast
local function update_battery(now)
    local used = battery:consumed_mah(0)
    if not used then return end
    if last_mah and vehicle:get_likely_flying() then
        local dt = (now - last_mah_ms) * 0.001
        if dt >= 1.0 then
            local r = (used - last_mah) / dt
            if r >= 0 then
                rate = rate and (0.9 * rate + 0.1 * r) or r
            end
            last_mah, last_mah_ms = used, now
        end
    else
        last_mah, last_mah_ms = used, now
    end
end

local function seconds_to_land_at_port(loc)
    -- climb to RTN_ALT, fly home, descend, land slowly for the last LAND_ALT_LOW
    local alt = rel_alt(loc)
    local rtn = math.max(P_RTN_ALT:get(), alt)
    local low = math.min(nav.land_low, rtn)
    local t = math.max(0, rtn - alt) / nav.speed_up
    t = t + ahrs:get_home():get_distance(loc) / nav.speed
    t = t + math.max(0, rtn - low) / nav.speed_dn
    t = t + low / nav.land_spd
    return t + 5   -- settling at the turns
end

local function battery_short(loc)
    -- true when the battery left only just covers the trip home plus the reserve
    local cap = battery:pack_capacity_mah(0)
    local used = battery:consumed_mah(0)
    if (not rate) or (not cap) or cap <= 0 or (not used) then return false end
    left_mah = cap - used
    need_mah = rate * seconds_to_land_at_port(loc) * P_MARGIN:get() + cap * P_RESERVE:get() * 0.01
    return left_mah <= need_mah
end

-- ---------------------------------------------------------------- actions
local function start_return(why)
    if not vehicle:set_mode(MODE_GEESE) then
        say(MAV_CRITICAL, "could not enter GEESE mode for return")
        return
    end
    returning, reason = true, why
    phase = PH.CLIMB
    say(MAV_WARNING, string.format("%s return, left %.0f need %.0f mAh", why, left_mah, need_mah))
end

local function smoke_alarm()
    local v = math.floor(P_SMOKE:get() + 0.5)
    if v == 1 then
        P_SMOKE:set(0)
        return ahrs:get_location()
    elseif v == 2 then
        P_SMOKE:set(0)
        return location_at(P_SPOT_N:get(), P_SPOT_E:get(), 0)
    end
    local sw = rc:get_aux_cached(AUX_SMOKE) or 0
    local rising = (sw == 2 and last_switch ~= 2)
    last_switch = sw
    if rising then return ahrs:get_location() end
    return nil
end

local function start_inspect(where)
    if not vehicle:set_mode(MODE_GEESE) then
        say(MAV_CRITICAL, "could not enter GEESE mode for inspection")
        return
    end
    spot, reason = where, "SMOKE"
    spot:alt(ahrs:get_home():alt() + math.floor(P_INSP_ALT:get() * 100))
    local here = ahrs:get_location()
    local d = spot:get_distance(here)
    -- start the circle on the side facing the drone
    theta = (d > 1) and math.rad(spot:get_bearing(here)) or 0
    turned, next_photo, photos = 0, 0, 0
    phase = PH.GOTO
    local home = ahrs:get_home()
    local ne = home:get_distance_NE(spot)
    say(MAV_WARNING, string.format("SMOKE alarm at N%.0f E%.0f m: inspecting", ne:x(), ne:y()))
end

local function point_on_circle()
    local p = spot:copy()
    p:offset(P_RADIUS:get() * math.cos(theta), P_RADIUS:get() * math.sin(theta))
    -- camera (nose) looks at the smoke
    return p, wrap360(math.deg(theta) + 180)
end

-- ---------------------------------------------------------------- GEESE state machine
local function run_geese(loc)
    if phase == PH.IDLE then
        -- entered by the operator: just hold here
        return
    end

    if (phase == PH.GOTO or phase == PH.ORBIT) and battery_short(loc) then
        start_return("BATTERY")
        return
    end

    if phase == PH.GOTO then
        local p, yaw = point_on_circle()
        -- travel at the return height (above the tanks), go down to the inspection height only near the spot
        local far = p:get_distance(loc) > 12
        if far then
            p:alt(ahrs:get_home():alt() + math.floor(math.max(P_RTN_ALT:get(), P_INSP_ALT:get()) * 100))
        end
        local d = fly_to(p, nil)
        if d and d < 2.5 and not far then
            -- arrived: turn the nose to the smoke before circling
            fly_to(p, yaw)
        end
        if d and d < 2.5 and math.abs(rel_alt(loc) - P_INSP_ALT:get()) < 2 then
            phase = PH.ORBIT
            say(MAV_INFO, string.format("circling %.0f m, %d laps", P_RADIUS:get(), math.floor(P_LAPS:get())))
        end

    elseif phase == PH.ORBIT then
        local step = P_ORB_SPD:get() / math.max(P_RADIUS:get(), 1) * UPDATE_MS * 0.001
        -- only advance the target while the drone keeps up with it
        local p = point_on_circle()
        if p:get_distance(loc) < 4 then
            theta = theta + step
            turned = turned + step
        end
        local q, yaw = point_on_circle()
        -- feed-forward: move along the circle (tangent) at ORB_SPD
        local v = P_ORB_SPD:get()
        fly_to(q, yaw, -math.sin(theta) * v, math.cos(theta) * v)
        if turned >= next_photo and next_photo < 2 * math.pi * P_LAPS:get() - 1e-3 then
            camera:take_picture(0)
            photos = photos + 1
            next_photo = next_photo + 2 * math.pi / math.max(P_PHOTOS:get(), 1)
        end
        if turned >= 2 * math.pi * P_LAPS:get() then
            say(MAV_INFO, string.format("inspection done, %d photos", photos))
            if battery_short(loc) then
                start_return("BATTERY")
            else
                phase = PH.IDLE
                if vehicle:set_mode(MODE_AUTO) then
                    say(MAV_INFO, "resume patrol")
                else
                    say(MAV_WARNING, "could not resume AUTO: holding")
                end
            end
        end

    elseif phase == PH.CLIMB then
        local target = loc:copy()
        target:alt(ahrs:get_home():alt() + math.floor(math.max(P_RTN_ALT:get(), rel_alt(loc)) * 100))
        fly_to(target)
        if rel_alt(loc) >= P_RTN_ALT:get() - 1.5 then
            phase = PH.RETURN
            say(MAV_INFO, "above the tanks: flying to the port")
        end

    elseif phase == PH.RETURN then
        local port = location_at(0, 0, math.max(P_RTN_ALT:get(), 0))
        local d = fly_to(port)
        if d and d < 1.5 then
            phase = PH.IDLE
            say(MAV_INFO, "over the port: landing")
            vehicle:set_mode(MODE_LAND)
        end
    end
end

-- ---------------------------------------------------------------- main loop
local last_mode = -1

local function log(mode)
    logger:write("GEES", "Ph,Mode,Left,Need,Rate,Pho", "BBfffB", "------", "------",
        phase, mode, left_mah, need_mah, rate or 0, photos)
end

local function update()
    if P_ENABLE:get() < 0.5 then
        return update, 1000
    end
    if not arming:is_armed() then
        if phase ~= PH.IDLE or returning then reset() end
        if P_SMOKE:get() ~= 0 then
            P_SMOKE:set(0)    -- an alarm left over from the last flight must not start the next one
        end
        last_switch = rc:get_aux_cached(AUX_SMOKE) or 0
        return update, UPDATE_MS
    end

    local now = millis():tofloat()
    local loc = ahrs:get_location()
    if not loc or not ahrs:get_home() then
        return update, UPDATE_MS
    end
    update_battery(now)
    if now - last_nav_read_ms > 5000 then
        read_nav_params()
        last_nav_read_ms = now
    end

    local mode = vehicle:get_mode()
    if mode ~= last_mode then
        if last_mode == MODE_GEESE and phase ~= PH.IDLE and mode ~= MODE_LAND and mode ~= MODE_AUTO then
            say(MAV_WARNING, "operator took control")
        end
        if mode ~= MODE_GEESE then phase = PH.IDLE end
        last_mode = mode
    end

    if mode == MODE_AUTO and not returning then
        local short = battery_short(loc)
        if short then
            start_return("BATTERY")
        else
            local where = smoke_alarm()
            if where then start_inspect(where) end
        end
        if now - last_report_ms > 15000 and rate then
            last_report_ms = now
            say(MAV_INFO, string.format("batt left %.0f mAh, need %.0f mAh home", left_mah, need_mah))
        end
    elseif mode == MODE_GEESE then
        if returning and smoke_alarm() then
            say(MAV_WARNING, "smoke alarm ignored: returning to port")
        end
        run_geese(loc)
    else
        -- other modes: the operator (or a stock failsafe) is in control; still consume alarms
        smoke_alarm()
    end

    log(mode)
    return update, UPDATE_MS
end

say(MAV_INFO, "loaded (mode 101 = Geese)")
return update, 1000
