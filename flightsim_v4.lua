-- 3rd-Person Flight Simulator v4 for TI-Nspire CX II
-- Aircraft: Sport Prop, F/A-18 Blue Angels (Mach 1.8), X-43A (Mach 9.6)
-- Controls:
--   Up / Down      pitch nose up / down   (press "i" to invert)
--   Left / Right   bank in the air, steer on the ground
--   + / -          throttle
--   c              level wings and nose
--   p              change aircraft (resets the flight)
--   v              change camera distance
--   g              graphics quality HIGH / MED / LOW
--   enter          pause
--   r or esc       reset

local sin, cos, tan, abs, floor, sqrt, atan =
    math.sin, math.cos, math.tan, math.abs, math.floor, math.sqrt, math.atan
local min, max, ceil = math.min, math.max, math.ceil
local pi = math.pi

------------------------------------------------------------
-- Constants and state
------------------------------------------------------------
local W, H, CX, CY = 318, 212, 159, 106
local F = 230                 -- focal length
local NEAR = 2
local G = 1.5                 -- wheel offset of the current aircraft
local WL = -20                -- water level
local HR, HG, HB = 172, 200, 225   -- haze colour (fog and horizon)
local LX, LY, LZ = 0.45, 0.8, 0.4  -- light direction

local p, crashed, paused, invert, showHelp, crashMsg
local frame, lastT = 0, 0
local trail, trailT = {}, 0
local propA = 0
local Q, qLevel = {}, 1

-- aircraft
local PL, MODELS, curPl, pl = {}, {}, 1, nil
local gearDown = true

-- camera
local camX, camY, camZ, camYaw, camPitch, camSP = 0, 5, -80, 0, -0.2, 0
local camGH = 0
local camDist, camDi = 26, 1
local CAMM = {1, 1.7, 0.6}
local cYw, sYw, cPt, sPt = 1, 0, 1, 0

-- terrain LOD ring state
local NRING, NH, DMAX, DMAX2, DMAXF, DMAXF2 = 7, 6, 23000, 23000 * 23000, 13800, 13800 * 13800
local FOGS, FOGE, KMIN = 9500, 9500, 1
local RS, RCI, RCJ = {}, {}, {}
local AX0, AX1, AZ0, AZ1 = {}, {}, {}, {}
local OM, HC, HCN, CCOL = {}, {}, {}, {}
local SEQ = {}
local VX, VY, VZ, VH, SXa, SYa, VS = {}, {}, {}, {}, {}, {}, {}
local cr = {stamp = 0}
local items, nItems, gFrames, gX, gZ = {}, 0, 99, 0, 0

-- object classes: 1 = small (trees, houses), 2 = medium, 3 = large towers
local CELLS = {600, 2400, 9600}
local CC, CCN = {{}, {}, {}}, {0, 0, 0}
local OBS = {200, 330, 520}   -- height above ground below which obstacles matter

------------------------------------------------------------
-- Aircraft definitions
-- T = thrust acceleration (m/s^2), vsl/valt = top speed at sea level / at altitude
-- (m/s), altFull = altitude where valt is reached, grav = gravity along flight path
------------------------------------------------------------
PL = {
    {name = "SPORT PROP", short = "PROP",
     T = 20, vsl = 125, valt = 125, altFull = 1, e = 1, lin = 0.1, grav = 25,
     stall = 35, rot = 45, G = 1.5, gear = true, w0 = 0.8, K = 1e9,
     cam = 26, rad = 5, sc = 1, tail = 5.2, prop = true, maxSink = 15,
     pstep = 0.04, rstep = 0.07,
     note = "Take off at 160 km/h, then pull up"},
    {name = "F/A-18 BLUE ANGELS", short = "F/A-18",
     T = 12, vsl = 380, valt = 531, altFull = 11000, e = 0.6, lin = 0.012, grav = 9.81,
     stall = 62, rot = 75, G = 1.65, gear = true, w0 = 0.65, K = 150,
     cam = 40, rad = 6.5, sc = 1.7, tail = 8.9, maxSink = 10,
     pstep = 0.035, rstep = 0.07,
     note = "Rotate at 270 km/h. Top speed Mach 1.8"},
    {name = "X-43A", short = "X-43A",
     T = 35, vsl = 250, valt = 2900, altFull = 30000, e = 1.4, lin = 0, grav = 9.81,
     stall = 140, rot = 1e9, G = 0.3, gear = false, w0 = 0.35, K = 350,
     cam = 11, rad = 1.6, sc = 0.4, tail = 1.9, maxSink = 0,
     pstep = 0.02, rstep = 0.05, fuel = 110,
     start = {alt = 12000, speed = 240, pitch = 0.05},
     note = "Air-launched at 12 km. + = boost. Mach 9.6"},
}

-- speed of sound (m/s) by altitude (m)
local function sos(alt)
    if alt < 11000 then return 340.3 - 0.0041 * alt end
    if alt < 20000 then return 295.2 end
    return min(310, 295.2 + 0.00067 * (alt - 20000))
end

------------------------------------------------------------
-- Quality settings
------------------------------------------------------------
local QL = {
    {name = "HIGH", s0 = 60, nh = 6, nring = 7, dmax = 23000, fogs = 9500,
     lim = {2700, 9000, 23000}, rad = {3, 4, 3}, clouds = true, windows = true},
    {name = "MED", s0 = 100, nh = 5, nring = 6, dmax = 15000, fogs = 6500,
     lim = {1800, 6000, 15000}, rad = {2, 3, 2}, clouds = false, windows = false},
    {name = "LOW", s0 = 140, nh = 4, nring = 6, dmax = 16000, fogs = 6500,
     lim = {1200, 4500, 12000}, rad = {2, 2, 2}, clouds = false, windows = false},
}

local function setQuality(level)
    qLevel = level
    Q = QL[level]
    NRING, NH, DMAX, FOGS = Q.nring, Q.nh, Q.dmax, Q.fogs
    DMAX2 = DMAX * DMAX
    DMAXF = DMAX * 0.6
    DMAXF2 = DMAXF * DMAXF
    for k = 1, 8 do
        RS[k] = Q.s0 * 2 ^ (k - 1)
        HC[k], CCOL[k], HCN[k] = {}, {}, 0
    end
    SEQ = {}
    local n2 = 2 * NH
    for a = 0, NH - 1 do SEQ[#SEQ + 1] = a end
    for a = n2 - 1, NH, -1 do SEQ[#SEQ + 1] = a end
    CC, CCN = {{}, {}, {}}, {0, 0, 0}
    gFrames = 99
end

------------------------------------------------------------
-- Colour helpers
------------------------------------------------------------
local function setCol(gc, r, g, b)
    if r < 0 then r = 0 elseif r > 255 then r = 255 end
    if g < 0 then g = 0 elseif g > 255 then g = 255 end
    if b < 0 then b = 0 elseif b > 255 then b = 255 end
    gc:setColorRGB(floor(r + 0.5), floor(g + 0.5), floor(b + 0.5))
end

local function fogCol(gc, r, g, b, t)
    if t > 1 then t = 1 elseif t < 0 then t = 0 end
    setCol(gc, r + (HR - r) * t, g + (HG - g) * t, b + (HB - b) * t)
end

-- atmospheric fog amount for a distance (cheap rational approximation of 1-exp(-x))
local function fogT(d)
    local q = d / FOGE
    local x = q * sqrt(q)
    return 1 - 1 / (1 + x + x * x * 0.5)
end

local function arc(gc, cx, cy, rx, ry)
    gc:fillArc(floor(cx - rx), floor(cy - ry), floor(rx * 2) + 1, floor(ry * 2) + 1, 0, 360)
end

------------------------------------------------------------
-- Terrain height (flat around the airport, hills, mountains, lakes)
------------------------------------------------------------
local function runwayDist(x, z)
    local dz = 0
    if z < -100 then dz = z + 100 elseif z > 1000 then dz = z - 1000 end
    return sqrt(x * x + dz * dz)
end

local function terrainH(x, z)
    local f = (runwayDist(x, z) - 700) / 1900
    if f <= 0 then return 0 end
    if f > 1 then f = 1 end
    f = f * f * (3 - 2 * f)
    local a = sin(x * 0.00041 + sin(z * 0.00023) * 1.7) *
              cos(z * 0.00037 + sin(x * 0.00019 + 1) * 1.5)
    local b = sin(x * 0.0011 + z * 0.0007 + 2) * sin(z * 0.0013 - x * 0.0005 + 0.5)
    local c = sin(x * 0.0029 + 1) * sin(z * 0.0031 + 2)
    local d = sin(x * 0.011 + z * 0.007) * sin(z * 0.013 - x * 0.009)
    local h = 520 * a + 160 * b + 45 * c + 12 * d + 150
    if h > 0 then h = h * (1 + h * 0.0006) end
    h = h * f
    if h < WL then h = WL end
    return h
end

------------------------------------------------------------
-- Procedural objects (generated per class and cell)
------------------------------------------------------------
local function rnd(i, j, k)
    local v = sin(i * 127.1 + j * 311.7 + k * 74.7) * 43758.5453
    return v - floor(v)
end

local BCOL = {{176, 176, 186}, {170, 98, 78}, {104, 140, 178}, {204, 184, 146}}

local function validSpot(x, z)
    if runwayDist(x, z) < 900 then return nil end
    local gy = terrainH(x, z)
    if gy <= WL + 3 then return nil end
    local e = 14
    local dh = max(abs(terrainH(x + e, z) - gy), abs(terrainH(x, z + e) - gy))
    if dh > 7 then return nil end
    return gy
end

local function makeBuilding(x, z, gy, w, h, ci)
    local col = BCOL[ci]
    return {x = x, z = z, gy = gy, w = w, h = h, r = col[1], g = col[2], b = col[3]}
end

local function genCell(cls, i, j)
    local cs = CELLS[cls]
    local x0, z0 = i * cs, j * cs
    local c = {bs = {}, ts = {}}
    local salt = cls * 100

    if cls == 1 then
        local r = rnd(i, j, salt + 1)
        if r < 0.30 then
            local x = x0 + cs * (0.15 + 0.7 * rnd(i, j, salt + 2))
            local z = z0 + cs * (0.15 + 0.7 * rnd(i, j, salt + 3))
            local gy = validSpot(x, z)
            if gy then
                c.bs[1] = makeBuilding(x, z, gy, 12 + rnd(i, j, salt + 4) * 20,
                                       25 + (rnd(i, j, salt + 5) ^ 2) * 65,
                                       floor(rnd(i, j, salt + 6) * 4) + 1)
            end
        elseif r < 0.75 then
            local cx0 = x0 + cs * (0.2 + 0.6 * rnd(i, j, salt + 7))
            local cz0 = z0 + cs * (0.2 + 0.6 * rnd(i, j, salt + 8))
            if runwayDist(cx0, cz0) > 900 then
                for k = 1, 4 do
                    local x = cx0 + (rnd(i, j, salt + 10 + k) - 0.5) * 140
                    local z = cz0 + (rnd(i, j, salt + 20 + k) - 0.5) * 140
                    local gy = terrainH(x, z)
                    if gy > WL + 6 and gy < 450 then
                        c.ts[#c.ts + 1] = {x = x, z = z, gy = gy, h = 9 + rnd(i, j, salt + 30 + k) * 11}
                    end
                end
            end
        end
    elseif cls == 2 then
        if rnd(i, j, salt + 1) < 0.85 then
            for k = 1, 2 do
                for at = 1, 3 do
                    local x = x0 + cs * (0.05 + 0.9 * rnd(i, j, salt + k * 10 + at))
                    local z = z0 + cs * (0.05 + 0.9 * rnd(i, j, salt + k * 10 + at + 5))
                    local gy = validSpot(x, z)
                    if gy then
                        c.bs[#c.bs + 1] = makeBuilding(x, z, gy, 24 + rnd(i, j, salt + k * 3) * 20,
                                                       90 + (rnd(i, j, salt + k * 4 + 1) ^ 2) * 130,
                                                       floor(rnd(i, j, salt + k * 5 + 2) * 4) + 1)
                        break
                    end
                end
            end
        end
    else
        if rnd(i, j, salt + 1) < 0.9 then
            for at = 1, 4 do
                local cx0 = x0 + cs * (0.1 + 0.8 * rnd(i, j, salt + at * 2))
                local cz0 = z0 + cs * (0.1 + 0.8 * rnd(i, j, salt + at * 2 + 1))
                if validSpot(cx0, cz0) then
                    for k = 1, 3 do
                        local x = cx0 + (rnd(i, j, salt + 20 + k) - 0.5) * 500
                        local z = cz0 + (rnd(i, j, salt + 30 + k) - 0.5) * 500
                        local gy = validSpot(x, z)
                        if gy then
                            c.bs[#c.bs + 1] = makeBuilding(x, z, gy, 30 + rnd(i, j, salt + 40 + k) * 30,
                                                           220 + rnd(i, j, salt + 50 + k) * 200,
                                                           floor(rnd(i, j, salt + 60 + k) * 4) + 1)
                        end
                    end
                    break
                end
            end
        end
    end
    return c
end

local function getCellC(cls, i, j)
    local key = i * 10007 + j
    local c = CC[cls][key]
    if c then return c end
    if CCN[cls] > 400 then CC[cls] = {}; CCN[cls] = 0 end
    c = genCell(cls, i, j)
    CC[cls][key] = c
    CCN[cls] = CCN[cls] + 1
    return c
end

local function cloudAt(i, j)
    if rnd(i, j, 41) > 0.35 then return nil end
    return {
        x = (i + rnd(i, j, 42)) * 2000,
        y = 420 + rnd(i, j, 43) * 350,
        z = (j + rnd(i, j, 44)) * 2000,
        k = 1 + rnd(i, j, 45) * 1.2
    }
end

------------------------------------------------------------
-- Aircraft models (local coords in metres: x right, y up, z forward)
------------------------------------------------------------
local CULL = {cull = true}

local function pnorm(v)
    local ax, ay, az = v[4] - v[1], v[5] - v[2], v[6] - v[3]
    local bx, by, bz = v[7] - v[1], v[8] - v[2], v[9] - v[3]
    local nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
    local l = sqrt(nx * nx + ny * ny + nz * nz)
    if l < 1e-9 then return 0, 1, 0 end
    return nx / l, ny / l, nz / l
end

local function addP(mdl, c, v, o)
    local n = #v / 3
    local nx, ny, nz = pnorm(v)
    local sx, sy, sz = 0, 0, 0
    for k = 1, n do
        sx = sx + v[3 * k - 2]; sy = sy + v[3 * k - 1]; sz = sz + v[3 * k]
    end
    local m = {v = v, n = n, r = c[1], g = c[2], b = c[3], nx = nx, ny = ny, nz = nz,
               cx = sx / n, cy = sy / n, cz = sz / n}
    if o then
        for key, val in pairs(o) do m[key] = val end
    end
    mdl[#mdl + 1] = m
end

local function mirror(v)
    local n = #v / 3
    local w = {}
    for k = n, 1, -1 do
        w[#w + 1] = -v[3 * k - 2]
        w[#w + 1] = v[3 * k - 1]
        w[#w + 1] = v[3 * k]
    end
    return w
end

-- add a polygon and its mirror image (x -> -x) with correct winding
local function addPM(mdl, c, v, o)
    addP(mdl, c, v, o)
    addP(mdl, c, mirror(v), o)
end

local function oct(cx, cy, z, r)
    local v = {}
    for k = 0, 7 do
        local a = k * pi / 4 + 0.3927
        v[#v + 1] = cx + r * cos(a)
        v[#v + 1] = cy + r * sin(a)
        v[#v + 1] = z
    end
    return v
end

local function rect(x0, y0, x1, y1, z)
    return {x0, y0, z, x1, y0, z, x1, y1, z, x0, y1, z}
end

-- fuselage from stations {z, halfwidth, top, bottom}, nose to tail
local function fuselage(mdl, ST, ctop, cside, cbot, cnose)
    for s = 1, #ST - 1 do
        local a, b = ST[s], ST[s + 1]
        local za, wa, ta, ba = a[1], a[2], a[3], a[4]
        local zb, wb, tb, bb = b[1], b[2], b[3], b[4]
        local ct, cs = ctop, cside
        if s == 1 and cnose then ct, cs = cnose[1], cnose[2] end
        addP(mdl, ct, {-wa, ta, za, wa, ta, za, wb, tb, zb, -wb, tb, zb}, CULL)
        addP(mdl, cs, {wa, ta, za, wa, ba, za, wb, bb, zb, wb, tb, zb}, CULL)
        addP(mdl, cbot, {wa, ba, za, -wa, ba, za, -wb, bb, zb, wb, bb, zb}, CULL)
        addP(mdl, cs, {-wa, ba, za, -wa, ta, za, -wb, tb, zb, -wb, bb, zb}, CULL)
    end
end

local function buildProp()
    local m = {}
    local ST = {
        {4.0, 0.35, 0.35, -0.35},
        {2.2, 0.75, 0.75, -0.65},
        {-0.4, 0.70, 0.90, -0.60},
        {-4.8, 0.20, 0.30, -0.10}
    }
    fuselage(m, ST, {238, 238, 244}, {222, 224, 232}, {150, 155, 165},
             {{205, 45, 40}, {185, 40, 36}})
    local red = {215, 52, 46}
    addPM(m, red, {0.7, -0.15, 1.8, 5.0, 0.05, 0.8, 5.0, 0.05, -0.5, 0.7, -0.15, -0.9})
    addPM(m, red, {0.3, 0.1, -3.8, 2.4, 0.15, -4.6, 2.4, 0.15, -5.3, 0.3, 0.1, -5.0})
    addP(m, red, {0, 0.3, -3.2, 0, 1.9, -4.7, 0, 1.9, -5.3, 0, 0.1, -5.0})
    -- landing gear (fixed)
    for _, sg in ipairs({1, -1}) do
        local x = sg * 1.3
        addP(m, {95, 95, 100}, {x - 0.06, -0.1, 0.9, x + 0.06, -0.1, 0.9,
                                x + 0.06, -1.15, 0.9, x - 0.06, -1.15, 0.9})
        addP(m, {28, 28, 32}, {x - 0.14, -1.0, 0.9, x + 0.14, -1.0, 0.9,
                               x + 0.14, -1.5, 0.9, x - 0.14, -1.5, 0.9})
    end
    -- canopy
    local B = {bias = 4}
    addP(m, {80, 125, 195}, {-0.45, 0.78, 1.7, 0.45, 0.78, 1.7, 0.5, 1.2, 0.5, -0.5, 1.2, 0.5}, B)
    addP(m, {60, 100, 170}, {-0.5, 1.2, 0.5, 0.5, 1.2, 0.5, 0.45, 1.05, -1.5, -0.45, 1.05, -1.5}, B)
    addP(m, {226, 229, 236}, {-0.45, 1.05, -1.5, 0.45, 1.05, -1.5, 0.35, 0.7, -1.5, -0.35, 0.7, -1.5}, B)
    return m
end

local function buildF18()
    local m = {}
    local BL, BLS, GD = {10, 55, 160}, {8, 42, 128}, {235, 188, 28}
    local ST = {
        {8.6, 0.10, 0.12, -0.12},
        {5.8, 0.50, 0.55, -0.45},
        {3.2, 0.78, 0.92, -0.70},
        {-0.5, 1.15, 0.88, -0.78},
        {-4.8, 1.10, 0.72, -0.72},
        {-8.4, 0.90, 0.50, -0.55}
    }
    fuselage(m, ST, BL, BLS, GD, nil)
    addP(m, {70, 70, 78}, {-0.9, 0.5, -8.4, 0.9, 0.5, -8.4, 0.9, -0.55, -8.4, -0.9, -0.55, -8.4}, CULL)

    -- wings, stabilators (blue on top, gold underneath), twin canted tails
    local TOP = {14, 60, 170}
    local two = {c2 = GD}
    addPM(m, TOP, {1.1, -0.1, 1.8, 5.7, 0.15, -0.6, 5.7, 0.15, -2.6, 1.1, -0.1, -3.6}, two)
    addPM(m, TOP, {1.3, -0.1, -5.2, 4.0, 0.0, -7.3, 4.0, 0.0, -8.4, 1.3, -0.1, -8.2}, two)
    addPM(m, {12, 52, 150}, {0.95, 0.7, -3.4, 1.8, 3.0, -6.0, 1.8, 3.0, -7.5, 0.95, 0.7, -7.8})

    -- canopy
    local B = {bias = 6}
    addP(m, {60, 80, 115}, {-0.5, 0.92, 5.2, 0.5, 0.92, 5.2, 0.42, 1.48, 3.6, -0.42, 1.48, 3.6}, B)
    addP(m, {50, 68, 105}, {-0.42, 1.48, 3.6, 0.42, 1.48, 3.6, 0.36, 1.32, 1.3, -0.36, 1.32, 1.3}, B)
    addPM(m, {70, 92, 128}, {0.5, 0.92, 5.2, 0.42, 1.48, 3.6, 0.36, 1.32, 1.3, 0.85, 0.9, 1.3}, B)
    addP(m, BL, {-0.36, 1.32, 1.3, 0.36, 1.32, 1.3, 0.8, 0.88, 0.0, -0.8, 0.88, 0.0}, B)

    -- engine nozzles and afterburner flames
    for _, sx in ipairs({-0.5, 0.5}) do
        addP(m, {60, 60, 66}, oct(sx, 0, -8.45, 0.46), {bias = 1})
        addP(m, {20, 20, 24}, oct(sx, 0, -8.48, 0.30), {bias = 2})
        addP(m, {255, 130, 30}, oct(sx, 0, -9.4, 0.38), {flame = true, fz = -8.5})
        addP(m, {255, 235, 170}, oct(sx, 0, -10.4, 0.24), {flame = true, fz = -8.5})
        addP(m, {150, 190, 255}, oct(sx, 0, -12.6, 0.14), {flame = true, ab = true, fz = -8.5})
    end

    -- landing gear (retracts in flight)
    local GR = {gear = true}
    for _, sg in ipairs({1, -1}) do
        local x = sg * 1.6
        addP(m, {95, 95, 100}, {x - 0.07, -0.6, -0.4, x + 0.07, -0.6, -0.4,
                                x + 0.07, -1.4, -0.4, x - 0.07, -1.4, -0.4}, GR)
        addP(m, {28, 28, 32}, {x - 0.17, -1.15, -0.4, x + 0.17, -1.15, -0.4,
                               x + 0.17, -1.65, -0.4, x - 0.17, -1.65, -0.4}, GR)
    end
    addP(m, {95, 95, 100}, {-0.06, -0.5, 5.0, 0.06, -0.5, 5.0, 0.06, -1.3, 5.0, -0.06, -1.3, 5.0}, GR)
    addP(m, {28, 28, 32}, {-0.12, -1.15, 5.0, 0.12, -1.15, 5.0, 0.12, -1.65, 5.0, -0.12, -1.65, 5.0}, GR)
    return m
end

local function buildX43()
    local m = {}
    local ST = {
        {1.9, 0.04, 0.06, -0.06},
        {0.2, 0.60, 0.13, -0.26},
        {-1.85, 0.76, 0.13, -0.26}
    }
    fuselage(m, ST, {215, 218, 226}, {180, 183, 192}, {55, 58, 66}, {{45, 45, 52}, {38, 38, 45}})
    addP(m, {60, 60, 68}, {-0.76, 0.13, -1.85, 0.76, 0.13, -1.85, 0.76, -0.26, -1.85, -0.76, -0.26, -1.85}, CULL)

    -- scramjet engine module under the body
    local DK = {34, 34, 40}
    addPM(m, DK, {0.4, -0.26, 0.4, 0.4, -0.56, 0.4, 0.4, -0.56, -1.85, 0.4, -0.26, -1.85}, CULL)
    addP(m, DK, {-0.4, -0.56, -1.85, 0.4, -0.56, -1.85, 0.4, -0.56, 0.4, -0.4, -0.56, 0.4}, CULL)
    addP(m, {20, 20, 24}, {-0.4, -0.26, -1.85, 0.4, -0.26, -1.85, 0.4, -0.56, -1.85, -0.4, -0.56, -1.85},
         {bias = 1})

    -- twin fins and control surfaces
    addPM(m, {235, 235, 240}, {0.55, 0.13, -0.9, 0.62, 0.85, -1.55, 0.62, 0.85, -1.85, 0.55, 0.13, -1.85})
    addPM(m, {235, 235, 240}, {0.76, -0.02, -0.7, 1.05, -0.02, -1.45, 1.05, -0.02, -1.85, 0.76, -0.02, -1.85},
         {c2 = {120, 122, 130}})
    -- orange stripe on top
    addP(m, {230, 90, 30}, {-0.09, 0.131, 0.6, 0.09, 0.131, 0.6, 0.09, 0.131, -1.7, -0.09, 0.131, -1.7},
         {bias = 5})

    -- scramjet exhaust
    addP(m, {255, 140, 40}, rect(-0.38, -0.28, 0.38, -0.54, -2.6), {flame = true, fz = -1.85})
    addP(m, {255, 240, 180}, rect(-0.22, -0.32, 0.22, -0.50, -3.6), {flame = true, fz = -1.85})
    addP(m, {160, 200, 255}, rect(-0.12, -0.36, 0.12, -0.46, -5.0), {flame = true, ab = true, fz = -1.85})
    return m
end

------------------------------------------------------------
-- Camera
------------------------------------------------------------
local function updateCam(dt, snap)
    local k1 = snap and 1 or min(1, 4 * dt)
    local k2 = snap and 1 or min(1, 3 * dt)
    camYaw = camYaw + (p.yaw - camYaw) * k1
    camSP = camSP + (max(-1.1, min(1.1, p.pitch)) - camSP) * k2
    local D = camDist
    local cs = cos(camSP)
    camX = p.x - sin(camYaw) * cs * D
    camZ = p.z - cos(camYaw) * cs * D
    camGH = terrainH(camX, camZ)
    camY = max(p.y - sin(camSP) * D + D * 0.3, camGH + 3)
    camPitch = max(-1.3, min(1.3, camSP * 0.92 - 0.2))
end

local function camLin(dx, dy, dz)
    local x1 = dx * cYw - dz * sYw
    local z1 = dx * sYw + dz * cYw
    return x1, dy * cPt - z1 * sPt, dy * sPt + z1 * cPt
end

local function toCam(wx, wy, wz)
    return camLin(wx - camX, wy - camY, wz - camZ)
end

------------------------------------------------------------
-- Rendering primitives
------------------------------------------------------------
local XS, YS, ZS = {}, {}, {}
local OUTC = {}
local TX, TY = {}, {}
local P10 = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}

local function outTable(len)
    local o = OUTC[len]
    if not o then
        o = {}
        for q = 1, len do o[q] = 0 end
        OUTC[len] = o
    end
    return o
end

-- fill polygon (n vertices from arrays X, Y, Z starting after offset o) in camera space
local function fillCamN(gc, n, X, Y, Z, o)
    local allIn = true
    for i = 1, n do
        if Z[o + i] < NEAR then allIn = false; break end
    end
    if allIn then
        local out = outTable(2 * n + 2)
        local m = 0
        for i = 1, n do
            local z = Z[o + i]
            local sx = CX + F * X[o + i] / z
            local sy = CY - F * Y[o + i] / z
            if sx > 3000 then sx = 3000 elseif sx < -3000 then sx = -3000 end
            if sy > 3000 then sy = 3000 elseif sy < -3000 then sy = -3000 end
            out[m + 1] = sx
            out[m + 2] = sy
            m = m + 2
        end
        out[m + 1] = out[1]
        out[m + 2] = out[2]
        gc:fillPolygon(out)
    else
        local cnt = 0
        for i = 1, n do
            local j = i % n + 1
            local zi, zj = Z[o + i], Z[o + j]
            local ini, inj = zi >= NEAR, zj >= NEAR
            local xi, yi = X[o + i], Y[o + i]
            if ini then
                cnt = cnt + 1
                TX[cnt] = CX + F * xi / zi
                TY[cnt] = CY - F * yi / zi
            end
            if ini ~= inj then
                local t = (NEAR - zi) / (zj - zi)
                cnt = cnt + 1
                TX[cnt] = CX + F * (xi + t * (X[o + j] - xi)) / NEAR
                TY[cnt] = CY - F * (yi + t * (Y[o + j] - yi)) / NEAR
            end
        end
        if cnt < 3 then return end
        local out = outTable(2 * cnt + 2)
        local m = 0
        for i = 1, cnt do
            local sx, sy = TX[i], TY[i]
            if sx > 3000 then sx = 3000 elseif sx < -3000 then sx = -3000 end
            if sy > 3000 then sy = 3000 elseif sy < -3000 then sy = -3000 end
            out[m + 1] = sx
            out[m + 2] = sy
            m = m + 2
        end
        out[m + 1] = out[1]
        out[m + 2] = out[2]
        gc:fillPolygon(out)
    end
end

local function fillCam(gc, n)
    fillCamN(gc, n, XS, YS, ZS, 0)
end

local function line3(gc, ax, ay, az, bx, by, bz)
    local x1, y1, z1 = toCam(ax, ay, az)
    local x2, y2, z2 = toCam(bx, by, bz)
    if z1 < NEAR and z2 < NEAR then return end
    if z1 < NEAR then
        local t = (NEAR - z1) / (z2 - z1)
        x1, y1, z1 = x1 + t * (x2 - x1), y1 + t * (y2 - y1), NEAR
    elseif z2 < NEAR then
        local t = (NEAR - z2) / (z1 - z2)
        x2, y2, z2 = x2 + t * (x1 - x2), y2 + t * (y1 - y2), NEAR
    end
    local sx1, sy1 = CX + F * x1 / z1, CY - F * y1 / z1
    local sx2, sy2 = CX + F * x2 / z2, CY - F * y2 / z2
    if abs(sx1) > 3000 or abs(sy1) > 3000 or abs(sx2) > 3000 or abs(sy2) > 3000 then return end
    gc:drawLine(sx1, sy1, sx2, sy2)
end

local function quadGround(gc, x0, z0, x1, z1)
    local y = 0.05
    XS[1], YS[1], ZS[1] = toCam(x0, y, z0)
    XS[2], YS[2], ZS[2] = toCam(x1, y, z0)
    XS[3], YS[3], ZS[3] = toCam(x1, y, z1)
    XS[4], YS[4], ZS[4] = toCam(x0, y, z1)
    fillCam(gc, 4)
end

------------------------------------------------------------
-- Background: sky (darkens with altitude), sun, base ground colour
------------------------------------------------------------
local SUNX, SUNY, SUNZ = 0.55, 0.38, 0.74

local function drawBackground(gc)
    local hy = CY + F * tan(camPitch)
    local ua = min(1, max(0, camY / 38000))
    local tr, tg, tb = 40 + (6 - 40) * ua, 100 + (10 - 100) * ua, 200 + (38 - 200) * ua

    local bot = max(0, min(H, hy))
    if bot > 0 then
        local nb = 12
        local bh = bot / nb
        for k = 0, nb - 1 do
            local ym = (k + 0.5) * bh
            local t = (hy - ym) / (F * 0.9)
            if t < 0 then t = 0 elseif t > 1 then t = 1 end
            t = t ^ 0.7
            setCol(gc, HR + (tr - HR) * t, HG + (tg - HG) * t, HB + (tb - HB) * t)
            gc:fillRect(0, floor(k * bh), W, floor(bh) + 2)
        end
    end

    -- sun
    do
        local x1 = SUNX * cYw - SUNZ * sYw
        local z1 = SUNX * sYw + SUNZ * cYw
        local y2 = SUNY * cPt - z1 * sPt
        local z2 = SUNY * sPt + z1 * cPt
        if z2 > 0.05 then
            local sx, sy = CX + F * x1 / z2, CY - F * y2 / z2
            if sx > -40 and sx < W + 40 and sy > -40 and sy < H + 40 then
                setCol(gc, 190 - 120 * ua, 215 - 130 * ua, 240 - 120 * ua); arc(gc, sx, sy, 30, 30)
                setCol(gc, 235, 238, 225); arc(gc, sx, sy, 19, 19)
                setCol(gc, 255, 252, 225); arc(gc, sx, sy, 12, 12)
            end
        end
    end

    -- ground base: haze at the horizon fading to green low down (hides seams between cells);
    -- fully haze when high up, where the distant ground is hazy anyway
    if hy < H then
        local hzf = min(1, max(0, (camY - 800) / 2500))
        local gr, gg, gb = 84 + (HR - 84) * hzf, 130 + (HG - 130) * hzf, 66 + (HB - 66) * hzf
        local gy0 = max(0, floor(hy))
        local nb = 8
        local bh = (H - gy0) / nb
        for k = 0, nb - 1 do
            local ym = gy0 + (k + 0.5) * bh
            local t = (ym - hy) / (F * 0.5)
            if t < 0 then t = 0 elseif t > 1 then t = 1 end
            t = t ^ 0.6
            setCol(gc, HR + (gr - HR) * t, HG + (gg - HG) * t, HB + (gb - HB) * t)
            gc:fillRect(0, floor(gy0 + k * bh), W, floor(bh) + 2)
        end
    end
end

------------------------------------------------------------
-- Buildings, trees, clouds (drawn together with terrain cells)
------------------------------------------------------------
local function drawFace(gc, v, r, g, b, shade, t)
    for k = 1, 4 do
        XS[k], YS[k], ZS[k] = toCam(v[3 * k - 2], v[3 * k - 1], v[3 * k])
    end
    fogCol(gc, r * shade, g * shade, b * shade, t)
    fillCam(gc, 4)
end

local function winLines(gc, xa, za, xb, zb, base, nf, r, g, b, shade, t)
    fogCol(gc, r * shade, g * shade, b * shade, t)
    for k = 1, nf do
        local y = base + k * 16
        line3(gc, xa, y, za, xb, y, zb)
    end
end

local function drawBuilding(gc, b, d2)
    local dy = camY - b.gy
    local d = sqrt(d2 + dy * dy)
    local t = fogT(d)
    if t > 0.985 then return end
    local y0, y1 = b.gy - 4, b.gy + b.h
    local r, g, bl = b.r, b.g, b.b

    -- far LOD: just a vertical bar
    if d > 3500 then
        local x1c, y1c, z1c = toCam(b.x, y0, b.z)
        if z1c < NEAR then return end
        local s = F / z1c
        local hp = (y1 - y0) * s
        if hp < 1.2 then return end
        local sx, sy = CX + x1c * s, CY - y1c * s
        if sx < -30 or sx > W + 30 then return end
        local wp = max(2, floor(b.w * 2 * s) + 1)
        fogCol(gc, r * 0.62, g * 0.62, bl * 0.62, t)
        gc:fillRect(floor(sx - wp / 2), floor(sy - hp), wp, floor(hp) + 1)
        return
    end

    local x0, x1, z0, z1 = b.x - b.w, b.x + b.w, b.z - b.w, b.z + b.w
    local near = Q.windows and d < 700
    local nf = min(floor(b.h / 16), 12)

    if camX < x0 then
        drawFace(gc, {x0, y0, z0, x0, y0, z1, x0, y1, z1, x0, y1, z0}, r, g, bl, 0.45, t)
        if near then winLines(gc, x0, z0, x0, z1, b.gy, nf, r, g, bl, 0.27, t) end
    elseif camX > x1 then
        drawFace(gc, {x1, y0, z0, x1, y0, z1, x1, y1, z1, x1, y1, z0}, r, g, bl, 0.70, t)
        if near then winLines(gc, x1, z0, x1, z1, b.gy, nf, r, g, bl, 0.42, t) end
    end

    if camZ < z0 then
        drawFace(gc, {x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0}, r, g, bl, 0.45, t)
        if near then winLines(gc, x0, z0, x1, z0, b.gy, nf, r, g, bl, 0.27, t) end
    elseif camZ > z1 then
        drawFace(gc, {x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1}, r, g, bl, 0.67, t)
        if near then winLines(gc, x0, z1, x1, z1, b.gy, nf, r, g, bl, 0.40, t) end
    end

    if camY > y1 then
        drawFace(gc, {x0, y1, z0, x1, y1, z0, x1, y1, z1, x0, y1, z1}, r, g, bl, 0.92, t)
    end
end

local function drawTree(gc, tr, d2)
    local x1, y1, z1 = toCam(tr.x, tr.gy, tr.z)
    if z1 < 5 then return end
    local s = F / z1
    local sx, yb = CX + x1 * s, CY - y1 * s
    local hs = tr.h * s
    if hs < 1.5 or sx < -hs or sx > W + hs then return end
    local dy = camY - tr.gy
    local f = fogT(sqrt(d2 + dy * dy))
    if f > 0.95 then return end

    if d2 > 900 * 900 then
        fogCol(gc, 36, 100, 48, f)
        gc:fillPolygon({sx - hs * 0.3, yb, sx + hs * 0.3, yb, sx, yb - hs, sx - hs * 0.3, yb})
        return
    end

    local tw = max(1, hs * 0.08)
    fogCol(gc, 90, 60, 35, f)
    gc:fillRect(floor(sx - tw), floor(yb - hs * 0.3), floor(tw * 2) + 1, floor(hs * 0.3) + 1)
    fogCol(gc, 30, 92, 44, f)
    gc:fillPolygon({sx - hs * 0.30, yb - hs * 0.22, sx + hs * 0.30, yb - hs * 0.22,
                    sx, yb - hs * 0.72, sx - hs * 0.30, yb - hs * 0.22})
    fogCol(gc, 42, 115, 56, f)
    gc:fillPolygon({sx - hs * 0.22, yb - hs * 0.5, sx + hs * 0.22, yb - hs * 0.5,
                    sx, yb - hs, sx - hs * 0.22, yb - hs * 0.5})
end

local CLB = {
    {0, 0, 1.0}, {-1.3, -0.1, 0.75}, {1.3, -0.05, 0.8}, {0.5, 0.45, 0.7},
    {-0.6, 0.4, 0.65}, {2.2, -0.2, 0.5}, {-2.1, -0.15, 0.5}
}

local function drawCloud(gc, c, d2)
    local x1, y1, z1 = toCam(c.x, c.y, c.z)
    if z1 < 100 then return end
    local s = F / z1
    local sx, sy = CX + x1 * s, CY - y1 * s
    local rr = c.k * 100 * s
    if rr < 1.5 or sx < -rr * 3.5 or sx > W + rr * 3.5 or sy < -rr * 2 or sy > H + rr * 2 then return end
    local dy = camY - c.y
    local t = fogT(sqrt(d2 + dy * dy))
    if t > 0.95 then return end
    fogCol(gc, 186, 196, 214, t)
    arc(gc, sx, sy + rr * 0.15, rr * 2.4, rr * 0.55)
    fogCol(gc, 250, 250, 253, t)
    for i = 1, #CLB do
        local o = CLB[i]
        arc(gc, sx + o[1] * rr, sy - o[2] * rr, o[3] * rr, o[3] * rr * 0.7)
    end
end

local function drawItems(gc, lst)
    for i = 1, #lst do
        local it = lst[i]
        local k = it.k
        if k == 1 then drawBuilding(gc, it.o, it.d)
        elseif k == 2 then drawTree(gc, it.o, it.d)
        else drawCloud(gc, it.o, it.d) end
    end
end

------------------------------------------------------------
-- Gather visible objects (not every frame) and assign them to
-- terrain ring cells so terrain in front of them hides them
------------------------------------------------------------
local function ringOf(x, z)
    for k = KMIN, NRING do
        if x >= AX0[k] and x < AX1[k] and z >= AZ0[k] and z < AZ1[k] then return k end
    end
    return nil
end

local function gatherAll()
    local list, n = {}, 0
    local aglC = camY - camGH

    for cls = 1, 3 do
        local lim = Q.lim[cls]
        if aglC < lim then          -- nothing of this class can be seen from higher up
            local cs = CELLS[cls]
            local R = Q.rad[cls]
            local lim2 = lim * lim
            local cl2 = (lim + cs) * (lim + cs)
            local ci, cj = floor(camX / cs), floor(camZ / cs)
            for i = ci - R, ci + R do
                for j = cj - R, cj + R do
                    local mx, mz = (i + 0.5) * cs - camX, (j + 0.5) * cs - camZ
                    if mx * mx + mz * mz < cl2 and (mx * sYw + mz * cYw) > -cs * 0.8 then
                        local c = getCellC(cls, i, j)
                        for q = 1, #c.bs do
                            local b = c.bs[q]
                            local dx, dz = b.x - camX, b.z - camZ
                            local d2 = dx * dx + dz * dz
                            if d2 < lim2 and (dx * sYw + dz * cYw) > -b.w * 2 then
                                n = n + 1
                                list[n] = {d = d2, k = 1, o = b, x = b.x, z = b.z}
                            end
                        end
                        if cls == 1 then
                            for q = 1, #c.ts do
                                local t = c.ts[q]
                                local dx, dz = t.x - camX, t.z - camZ
                                local d2 = dx * dx + dz * dz
                                if d2 < 2400 * 2400 and (dx * sYw + dz * cYw) > 0 then
                                    n = n + 1
                                    list[n] = {d = d2, k = 2, o = t, x = t.x, z = t.z}
                                end
                            end
                        end
                    end
                end
            end
        end
    end

    if Q.clouds and aglC < 9000 then
        local ci, cj = floor(camX / 2000), floor(camZ / 2000)
        for i = ci - 3, ci + 3 do
            for j = cj - 3, cj + 3 do
                local cl = cloudAt(i, j)
                if cl then
                    local dx, dz = cl.x - camX, cl.z - camZ
                    local d2 = dx * dx + dz * dz
                    if d2 < 9000 * 9000 and (dx * sYw + dz * cYw) > 0 then
                        n = n + 1
                        list[n] = {d = d2, k = 3, o = cl, x = cl.x, z = cl.z}
                    end
                end
            end
        end
    end

    return list, n
end

local function dsort(a, b) return a.d > b.d end

local function prepareFrame()
    local aglC = camY - camGH
    KMIN = 1
    while KMIN < NRING and RS[KMIN] < aglC / 50 do KMIN = KMIN + 1 end
    FOGE = FOGS * min(7, 1 + max(0, camY) / 5000)

    for k = 1, NRING do
        local s = RS[k]
        local ci, cj = floor(camX / s), floor(camZ / s)
        RCI[k], RCJ[k] = ci, cj
        AX0[k], AX1[k] = (ci - NH) * s, (ci + NH) * s
        AZ0[k], AZ1[k] = (cj - NH) * s, (cj + NH) * s
        OM[k] = {}
    end

    local dxm, dzm = camX - gX, camZ - gZ
    if gFrames >= 4 or dxm * dxm + dzm * dzm > 40000 then
        items, nItems = gatherAll()
        table.sort(items, dsort)
        gX, gZ = camX, camZ
        gFrames = 0
    end
    gFrames = gFrames + 1

    for i = 1, nItems do
        local it = items[i]
        local dx, dz = it.x - camX, it.z - camZ
        it.d = dx * dx + dz * dz
        local k = ringOf(it.x, it.z)
        if k then
            local s = RS[k]
            local key = floor(it.x / s) * 20011 + floor(it.z / s)
            local lst = OM[k][key]
            if not lst then lst = {}; OM[k][key] = lst end
            lst[#lst + 1] = it
        end
    end
end

------------------------------------------------------------
-- Terrain: nested LOD rings drawn far to near
------------------------------------------------------------
-- base (unfogged) colour of a cell, packed as r*65536 + g*256 + b; cached per cell
local function cellBase(h1, h2, h3, h4, s, cx, cz)
    local r, g, b
    if h1 <= WL and h2 <= WL and h3 <= WL and h4 <= WL then
        r, g, b = 28, 80, 140
    else
        local ha = (h1 + h2 + h3 + h4) * 0.25
        local gx = ((h2 + h3) - (h1 + h4)) / (2 * s)
        local gz = ((h4 + h3) - (h1 + h2)) / (2 * s)
        local sl = sqrt(gx * gx + gz * gz)
        local dot = (0.8 - gx * 0.45 - gz * 0.4) / sqrt(1 + sl * sl)
        if dot < 0 then dot = 0 end
        local sh = 0.32 + 0.78 * dot

        if ha < WL + 12 then
            r, g, b = 205, 193, 142
        else
            local hz = rnd(floor(cx / 240), floor(cz / 240), 50)
            if hz < 0.30 and ha < 420 then r, g, b = 46, 98, 50
            elseif hz > 0.86 and ha < 200 then r, g, b = 178, 168, 88
            elseif hz > 0.78 and ha < 200 then r, g, b = 128, 110, 72
            else r, g, b = 94, 150, 72 end

            if ha > 330 then
                local u = (ha - 330) / 170
                if u > 1 then u = 1 end
                r, g, b = r + (128 - r) * u, g + (118 - g) * u, b + (108 - b) * u
            end
            if sl > 0.35 then
                local u = (sl - 0.35) / 0.3
                if u > 1 then u = 1 end
                r, g, b = r + (120 - r) * u, g + (112 - g) * u, b + (102 - b) * u
            end
            if ha > 560 then
                local u = (ha - 560) / 80
                if u > 1 then u = 1 end
                r, g, b = r + (238 - r) * u, g + (242 - g) * u, b + (248 - b) * u
            end
        end
        r, g, b = r * sh, g * sh, b * sh
    end
    if r > 255 then r = 255 end
    if g > 255 then g = 255 end
    if b > 255 then b = 255 end
    return floor(r + 0.5) * 65536 + floor(g + 0.5) * 256 + floor(b + 0.5)
end

-- compute one ring vertex lazily (only for cells that are actually visited)
local function compV(idx, a, b)
    local s = cr.s
    local wi, wj = cr.i0 + a, cr.j0 + b
    local wx, wz = wi * s, wj * s
    local key = wi * 20011 + wj
    local hc = cr.hc
    local h = hc[key]
    if not h then
        h = terrainH(wx, wz)
        hc[key] = h
        cr.hn = cr.hn + 1
    end
    local dx, dy, dz = wx - camX, h - camY, wz - camZ
    local x1 = dx * cYw - dz * sYw
    local z1 = dx * sYw + dz * cYw
    local y2 = dy * cPt - z1 * sPt
    local z2 = dy * sPt + z1 * cPt
    VX[idx], VY[idx], VZ[idx], VH[idx] = x1, y2, z2, h
    if z2 >= NEAR then
        local iz = F / z2
        local sx, sy = CX + x1 * iz, CY - y2 * iz
        if sx > 4000 then sx = 4000 elseif sx < -4000 then sx = -4000 end
        if sy > 4000 then sy = 4000 elseif sy < -4000 then sy = -4000 end
        SXa[idx], SYa[idx] = sx, sy
    else
        SXa[idx] = false
    end
    VS[idx] = cr.stamp
end

local function doCell(gc, a, b)
    local s = cr.s
    local wi, wj = cr.i0 + a, cr.j0 + b
    local x0, z0 = wi * s, wj * s

    if cr.hole and x0 >= cr.hx0 and x0 + s <= cr.hx1 and z0 >= cr.hz0 and z0 + s <= cr.hz1 then
        return
    end

    local mx, mz = x0 + s * 0.5 - camX, z0 + s * 0.5 - camZ
    local dh2 = mx * mx + mz * mz
    local vis = dh2 < DMAX2

    -- cheap view-cone rejection before any vertex work
    if vis and cr.cull then
        local rad = s * 1.5
        local fwdc = mx * sYw + mz * cYw
        if fwdc < -rad then
            vis = false
        else
            local lat = mx * cYw - mz * sYw
            local lim = fwdc * 0.8 + rad * 1.3
            if lat > lim or -lat > lim then vis = false end
        end
    end

    if vis then
        local m = cr.m
        local i1 = a * m + b + 1
        local i2 = i1 + m
        local i3 = i2 + 1
        local i4 = i1 + 1
        local st = cr.stamp
        if VS[i1] ~= st then compV(i1, a, b) end
        if VS[i2] ~= st then compV(i2, a + 1, b) end
        if VS[i3] ~= st then compV(i3, a + 1, b + 1) end
        if VS[i4] ~= st then compV(i4, a, b + 1) end

        if VZ[i1] >= NEAR or VZ[i2] >= NEAR or VZ[i3] >= NEAR or VZ[i4] >= NEAR then
            local sx1, sx2, sx3, sx4 = SXa[i1], SXa[i2], SXa[i3], SXa[i4]
            local allIn = sx1 and sx2 and sx3 and sx4
            local sy1, sy2, sy3, sy4
            local draw = true
            if allIn then
                sy1, sy2, sy3, sy4 = SYa[i1], SYa[i2], SYa[i3], SYa[i4]
                if (sx1 < -10 and sx2 < -10 and sx3 < -10 and sx4 < -10) or
                   (sx1 > W + 10 and sx2 > W + 10 and sx3 > W + 10 and sx4 > W + 10) or
                   (sy1 > H + 10 and sy2 > H + 10 and sy3 > H + 10 and sy4 > H + 10) or
                   (sy1 < -10 and sy2 < -10 and sy3 < -10 and sy4 < -10) then
                    draw = false
                end
            end
            if draw then
                local ckey = wi * 20011 + wj
                local col = cr.cc[ckey]
                if not col then
                    col = cellBase(VH[i1], VH[i2], VH[i3], VH[i4], s, x0 + s * 0.5, z0 + s * 0.5)
                    cr.cc[ckey] = col
                end
                local r = floor(col / 65536)
                local g = floor(col / 256) % 256
                local bl = col % 256

                local dy = camY - VH[i1]
                local t = fogT(sqrt(dh2 + dy * dy))
                if dh2 > DMAXF2 then
                    local e = (sqrt(dh2) - DMAXF) / (DMAX - DMAXF)
                    e = e * e
                    if e > t then t = e end
                end
                gc:setColorRGB(floor(r + (HR - r) * t + 0.5),
                               floor(g + (HG - g) * t + 0.5),
                               floor(bl + (HB - bl) * t + 0.5))

                if allIn then
                    P10[1], P10[2], P10[3], P10[4], P10[5] = sx1, sy1, sx2, sy2, sx3
                    P10[6], P10[7], P10[8], P10[9], P10[10] = sy3, sx4, sy4, sx1, sy1
                    gc:fillPolygon(P10)
                else
                    XS[1], YS[1], ZS[1] = VX[i1], VY[i1], VZ[i1]
                    XS[2], YS[2], ZS[2] = VX[i2], VY[i2], VZ[i2]
                    XS[3], YS[3], ZS[3] = VX[i3], VY[i3], VZ[i3]
                    XS[4], YS[4], ZS[4] = VX[i4], VY[i4], VZ[i4]
                    fillCam(gc, 4)
                end
            end
        end
    end

    -- objects standing in this cell are drawn right after it
    local lst = cr.om[wi * 20011 + wj]
    if lst then drawItems(gc, lst) end
end

local function drawRing(gc, k)
    local s = RS[k]
    local n2 = 2 * NH

    if HCN[k] > 1500 then HC[k] = {}; CCOL[k] = {}; HCN[k] = 0 end

    cr.s, cr.m = s, n2 + 1
    cr.i0, cr.j0 = RCI[k] - NH, RCJ[k] - NH
    cr.om, cr.hc, cr.cc, cr.hn = OM[k], HC[k], CCOL[k], 0
    cr.stamp = cr.stamp + 1
    cr.cull = camPitch > -0.35
    if k > KMIN then
        cr.hole = true
        cr.hx0, cr.hx1, cr.hz0, cr.hz1 = AX0[k - 1], AX1[k - 1], AZ0[k - 1], AZ1[k - 1]
    else
        cr.hole = false
    end

    -- painter's order: far to near along the dominant view axis
    if abs(sYw) > abs(cYw) then
        local fwd = sYw > 0
        for oi = 1, n2 do
            local a = fwd and (n2 - oi) or (oi - 1)
            for q = 1, n2 do doCell(gc, a, SEQ[q]) end
        end
    else
        local fwd = cYw > 0
        for oi = 1, n2 do
            local b = fwd and (n2 - oi) or (oi - 1)
            for q = 1, n2 do doCell(gc, SEQ[q], b) end
        end
    end

    HCN[k] = HCN[k] + cr.hn
end

------------------------------------------------------------
-- Runway
------------------------------------------------------------
local function drawRunway(gc)
    local z0, z1 = -100, 1000
    local zc = max(z0, min(z1, camZ))
    local d = sqrt(camX * camX + (camZ - zc) * (camZ - zc))
    if d > DMAX * 0.9 then return end

    -- hidden behind a hill?
    if d > 1600 then
        for i = 1, 8 do
            local f = i / 9
            local ray = camY + (2 - camY) * f
            if terrainH(camX * (1 - f), camZ + (zc - camZ) * f) > ray then return end
        end
    end

    local dy = camY
    local t = fogT(sqrt(d * d + dy * dy))
    fogCol(gc, 58, 58, 64, t)
    quadGround(gc, -15, z0, 15, z1)

    fogCol(gc, 225, 225, 225, t)
    quadGround(gc, -14.2, z0, -13.4, z1)
    quadGround(gc, 13.4, z0, 14.2, z1)

    if d < 1200 and camY < 400 then
        for z = -60, 940, 50 do
            if abs(z + 12 - camZ) < 800 then
                quadGround(gc, -0.8, z, 0.8, z + 25)
            end
        end
        for k = 0, 5 do
            local x = -12 + k * 4
            quadGround(gc, x, -92, x + 2, -72)
            quadGround(gc, x, 972, x + 2, 992)
        end
    end
end

------------------------------------------------------------
-- Aircraft math
------------------------------------------------------------
local pcr, psr, pcp, psp, pcy, psy = 1, 0, 1, 0, 1, 0

local function setPlaneTrig()
    pcr, psr = cos(p.roll), sin(p.roll)
    pcp, psp = cos(p.pitch), sin(p.pitch)
    pcy, psy = cos(p.yaw), sin(p.yaw)
end

local function rot(x, y, z)
    local x1 = x * pcr + y * psr
    local y1 = -x * psr + y * pcr
    local y2 = y1 * pcp + z * psp
    local z2 = -y1 * psp + z * pcp
    return x1 * pcy + z2 * psy, y2, -x1 * psy + z2 * pcy
end

------------------------------------------------------------
-- Shadow
------------------------------------------------------------
local SHAD = {
    0, 4.2, 0.5, 1.2, 4.6, 0.9, 4.6, -0.4, 0.6, -0.6, 0.6, -3, 1.9, -4.8, 1.9, -5.4,
    0, -5.2, -1.9, -5.4, -1.9, -4.8, -0.6, -3, -0.6, -0.6, -4.6, -0.4, -4.6, 0.9, -0.5, 1.2
}

local function drawShadow(gc)
    if p.y - G - p.gh > 600 then return end
    local cy_, sy_ = cos(p.yaw), sin(p.yaw)
    local sc = pl.sc
    local n = #SHAD / 2
    for i = 1, n do
        local x, z = SHAD[2 * i - 1] * sc, SHAD[2 * i] * sc
        local wx = p.x + x * cy_ + z * sy_
        local wz = p.z - x * sy_ + z * cy_
        XS[i], YS[i], ZS[i] = toCam(wx, p.gh + 0.2, wz)
    end
    gc:setColorRGB(30, 46, 30)
    fillCam(gc, n)
end

------------------------------------------------------------
-- Aircraft drawing (matrix transform, back-face culling, painter sort)
------------------------------------------------------------
local PX, PY, PZ, PZa, PM, ORD = {}, {}, {}, {}, {}, {}
local ordN = 0
local BLADE = {n = 4, r = 35, g = 35, b = 40, nx = 0, ny = 0, nz = 1, cx = 0, cy = 0, cz = 4.15}
local BV = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}

local function ordcmp(i, j) return PZa[i] > PZa[j] end

local function drawPlane(gc)
    local mdl = MODELS[curPl]

    -- model axes in world space, then in camera space
    local e1x, e1y, e1z = rot(1, 0, 0)
    local e2x, e2y, e2z = rot(0, 1, 0)
    local e3x, e3y, e3z = rot(0, 0, 1)
    local c1x, c1y, c1z = camLin(e1x, e1y, e1z)
    local c2x, c2y, c2z = camLin(e2x, e2y, e2z)
    local c3x, c3y, c3z = camLin(e3x, e3y, e3z)
    local tx, ty, tz = toCam(p.x, p.y, p.z)

    -- light and camera position expressed in model space
    local l1 = e1x * LX + e1y * LY + e1z * LZ
    local l2 = e2x * LX + e2y * LY + e2z * LZ
    local l3 = e3x * LX + e3y * LY + e3z * LZ
    local dxp, dyp, dzp = camX - p.x, camY - p.y, camZ - p.z
    local k1 = e1x * dxp + e1y * dyp + e1z * dzp
    local k2 = e2x * dxp + e2y * dyp + e2z * dzp
    local k3 = e3x * dxp + e3y * dyp + e3z * dzp

    -- exhaust flame length
    local fl = p.fl
    local fs = 0
    if fl > 0.02 then
        fs = 0.4 + 0.8 * fl
        if fl >= 0.75 then fs = fs * 1.8 end
        fs = fs * (1 + 0.1 * sin(frame * 2.3))
    end

    local np = 0
    local function emit(m, v, n, fz)
        np = np + 1
        local base = (np - 1) * 8
        local zsum = 0
        for k = 1, n do
            local x, y, z = v[3 * k - 2], v[3 * k - 1], v[3 * k]
            if fz then z = fz + (z - fz) * fs end
            local cz_ = tz + c1z * x + c2z * y + c3z * z
            PX[base + k] = tx + c1x * x + c2x * y + c3x * z
            PY[base + k] = ty + c1y * x + c2y * y + c3y * z
            PZ[base + k] = cz_
            zsum = zsum + cz_
        end
        PZa[np] = zsum / n - (m.bias or 0)
        PM[np] = m
        ORD[np] = np
    end

    for i = 1, #mdl do
        local m = mdl[i]
        local skip = false
        if m.gear and not gearDown then
            skip = true
        elseif m.flame then
            if fl <= 0.02 or (m.ab and fl < 0.75) then skip = true end
        elseif m.cull then
            if m.nx * (k1 - m.cx) + m.ny * (k2 - m.cy) + m.nz * (k3 - m.cz) <= 0 then skip = true end
        end
        if not skip then
            emit(m, m.v, m.n, m.flame and m.fz or nil)
        end
    end

    if pl.prop then
        for k = 0, 1 do
            local a = propA + k * pi / 2
            local c, s = cos(a), sin(a)
            local R, w = 1.25, 0.08
            BV[1], BV[2], BV[3] = -R * c + w * s, -R * s - w * c, 4.15
            BV[4], BV[5], BV[6] = R * c + w * s, R * s - w * c, 4.15
            BV[7], BV[8], BV[9] = R * c - w * s, R * s + w * c, 4.15
            BV[10], BV[11], BV[12] = -R * c - w * s, -R * s + w * c, 4.15
            emit(BLADE, BV, 4, nil)
        end
    end

    for q = np + 1, ordN do ORD[q] = nil end
    ordN = np
    table.sort(ORD, ordcmp)

    for q = 1, np do
        local i = ORD[q]
        local m = PM[i]
        local r, g, b = m.r, m.g, m.b
        local br
        if m.flame then
            br = 1
        else
            br = 0.55 + 0.45 * abs(m.nx * l1 + m.ny * l2 + m.nz * l3)
            if m.c2 and (m.nx * (k1 - m.cx) + m.ny * (k2 - m.cy) + m.nz * (k3 - m.cz)) < 0 then
                r, g, b = m.c2[1], m.c2[2], m.c2[3]
            end
        end
        setCol(gc, r * br, g * br, b * br)
        fillCamN(gc, m.n, PX, PY, PZ, (i - 1) * 8)
    end

    if crashed then
        local x1, y1, z1 = toCam(p.x, p.y + 1.5 * pl.sc, p.z)
        if z1 > NEAR then
            local s = F / z1 * max(0.5, pl.sc)
            local sx, sy = CX + x1 * F / z1, CY - y1 * F / z1
            local fl2 = 1 + 0.15 * sin(frame * 0.9)
            setCol(gc, 55, 55, 58);   arc(gc, sx, sy - 9 * s, 7 * s * fl2, 7 * s * fl2)
            setCol(gc, 205, 45, 20);  arc(gc, sx, sy - 2 * s, 7 * s * fl2, 6 * s * fl2)
            setCol(gc, 255, 140, 20); arc(gc, sx, sy - 2 * s, 4.8 * s * fl2, 4.2 * s * fl2)
            setCol(gc, 255, 232, 90); arc(gc, sx, sy - 1 * s, 2.5 * s * fl2, 2.2 * s * fl2)
        end
    end
end

------------------------------------------------------------
-- Exhaust trail
------------------------------------------------------------
local function drawTrail(gc)
    local nT = #trail
    local sc = pl.sc
    for i = 1, nT do
        local t = trail[i]
        local x1, y1, z1 = toCam(t[1], t[2], t[3])
        if z1 > 6 then
            local s = F / z1
            local age = nT - i
            local r = (0.3 + age * 0.07) * sc * s
            if r >= 0.8 then
                local f = age / 14
                fogCol(gc, 245, 245, 248, f * 0.8)
                arc(gc, CX + x1 * s, CY - y1 * s, r, r)
            end
        end
    end
end

------------------------------------------------------------
-- HUD
------------------------------------------------------------
local function ctext(gc, str, y)
    gc:drawString(str, CX - gc:getStringWidth(str) / 2, y, "top")
end

local function drawADI(gc, x, y, s)
    gc:clipRect("set", x, y, s, s)
    local cx0, cy0 = x + s / 2, y + s / 2
    gc:setColorRGB(90, 150, 225)
    gc:fillRect(x, y, s, s)
    local shift = p.pitch * s * 0.9
    local sr_, cr_ = sin(p.roll), cos(p.roll)
    local hx, hy = cx0 + shift * sr_, cy0 + shift * cr_
    local L = s * 2
    gc:setColorRGB(130, 90, 50)
    gc:fillPolygon({hx - cr_ * L, hy + sr_ * L,
                    hx + cr_ * L, hy - sr_ * L,
                    hx + cr_ * L + sr_ * L, hy - sr_ * L + cr_ * L,
                    hx - cr_ * L + sr_ * L, hy + sr_ * L + cr_ * L,
                    hx - cr_ * L, hy + sr_ * L})
    gc:setColorRGB(255, 255, 255)
    gc:drawLine(hx - cr_ * L, hy + sr_ * L, hx + cr_ * L, hy - sr_ * L)
    gc:setColorRGB(255, 220, 0)
    gc:drawLine(cx0 - 14, cy0, cx0 - 5, cy0)
    gc:drawLine(cx0 + 5, cy0, cx0 + 14, cy0)
    gc:drawLine(cx0 - 1, cy0, cx0 + 1, cy0)
    gc:drawLine(cx0, cy0 - 1, cx0, cy0 + 1)
    gc:clipRect("reset")
    gc:setColorRGB(255, 255, 255)
    gc:drawRect(x, y, s, s)
end

local function drawTape(gc)
    gc:setColorRGB(0, 0, 0)
    gc:fillRect(0, 0, W, 15)
    gc:setFont("sansserif", "r", 7)
    local hdg = (p.yaw * 180 / pi) % 360
    local base = floor(hdg / 5) * 5
    gc:setColorRGB(255, 255, 255)
    for k = -11, 11 do
        local ang = base + k * 5
        local x = CX + (ang - hdg) * 3.4
        if x > 6 and x < W - 6 then
            local a = ang % 360
            if a % 10 == 0 then
                gc:drawLine(x, 0, x, 4)
                if a % 30 == 0 then
                    local lab
                    if a == 0 then lab = "N"
                    elseif a == 90 then lab = "E"
                    elseif a == 180 then lab = "S"
                    elseif a == 270 then lab = "W"
                    else lab = tostring(a / 10) end
                    gc:drawString(lab, x - gc:getStringWidth(lab) / 2, 4, "top")
                end
            else
                gc:drawLine(x, 0, x, 2)
            end
        end
    end
    gc:setColorRGB(255, 220, 0)
    gc:fillPolygon({CX - 4, 15, CX + 4, 15, CX, 10, CX - 4, 15})
end

local function drawHUD(gc)
    drawTape(gc)
    drawADI(gc, 6, H - 28 - 48, 44)

    -- throttle (and fuel) bar
    gc:setFont("sansserif", "r", 7)
    local bx, by, bw, bh = W - 16, 34, 8, 70
    gc:setColorRGB(0, 0, 0)
    gc:fillRect(bx - 2, by - 12, bw + 4, bh + (pl.fuel and 26 or 14))
    gc:setColorRGB(255, 255, 255)
    gc:drawString("THR", bx - 5, by - 11, "top")
    gc:drawRect(bx, by, bw, bh)
    local fh = floor(bh * p.thr)
    if fh > 0 then
        gc:setColorRGB(60, 220, 90)
        gc:fillRect(bx + 1, by + bh - fh + 1, bw - 1, fh)
    end
    if pl.fuel then
        gc:setColorRGB(255, 255, 255)
        gc:drawString("FUEL", bx - 6, by + bh + 3, "top")
        gc:drawString(floor(p.fuel / pl.fuel * 100) .. "%", bx - 4, by + bh + 13, "top")
    end

    -- bottom info bar (2 lines)
    gc:setFont("sansserif", "r", 8)
    gc:setColorRGB(0, 0, 0)
    gc:fillRect(0, H - 28, W, 28)
    gc:setColorRGB(255, 255, 255)
    local agl = max(0, p.y - G - p.gh)
    local vs = floor(p.vy + 0.5)
    local mach = p.speed / sos(max(0, p.y))
    gc:drawString("SPD " .. floor(p.speed * 3.6) .. " km/h   MACH " .. string.format("%.2f", mach) ..
                  "   ALT " .. floor(p.y) .. " m   AGL " .. floor(agl) .. " m", 6, H - 27, "top")
    gc:drawString(pl.short .. "   VS " .. (vs >= 0 and "+" or "") .. vs .. " m/s   " .. Q.name, 6, H - 15, "top")

    local airborne = agl > 0.5
    if not crashed and not paused then
        gc:setFont("sansserif", "b", 11)
        if airborne and p.speed < pl.stall and frame % 12 < 7 then
            gc:setColorRGB(255, 60, 60)
            ctext(gc, "STALL", 24)
        elseif airborne and agl < 80 + p.speed * 0.5 and p.vy < -12 and frame % 12 < 7 then
            gc:setColorRGB(255, 160, 40)
            ctext(gc, "PULL UP", 24)
        elseif pl.fuel and p.fuel <= 0 and frame % 16 < 8 then
            gc:setColorRGB(255, 200, 60)
            ctext(gc, "BURNOUT - GLIDING", 24)
        end
    end

    if showHelp then
        gc:setColorRGB(0, 0, 0)
        gc:fillRect(24, 26, W - 48, 128)
        gc:setColorRGB(255, 255, 255)
        gc:drawRect(24, 26, W - 48, 128)
        gc:setFont("sansserif", "b", 10)
        ctext(gc, pl.name, 30)
        gc:setFont("sansserif", "r", 9)
        gc:drawString("+ / -  throttle     Up / Down  pitch", 34, 47, "top")
        gc:drawString("Left / Right  bank / steer", 34, 60, "top")
        gc:drawString("c level   v camera   g quality", 34, 73, "top")
        gc:drawString("p  change aircraft", 34, 86, "top")
        gc:drawString(pl.note, 34, 102, "top")
        gc:setFont("sansserif", "b", 9)
        ctext(gc, "Press + to start", 130)
    end

    if paused then
        gc:setFont("sansserif", "b", 11)
        gc:setColorRGB(255, 255, 255)
        ctext(gc, "PAUSED", 40)
    end

    if crashed then
        gc:setColorRGB(0, 0, 0)
        gc:fillRect(40, 60, W - 80, 52)
        gc:setColorRGB(255, 255, 255)
        gc:drawRect(40, 60, W - 80, 52)
        gc:setFont("sansserif", "b", 10)
        gc:setColorRGB(255, 80, 80)
        ctext(gc, crashMsg, 68)
        gc:setFont("sansserif", "r", 9)
        gc:setColorRGB(255, 255, 255)
        ctext(gc, "Press r to try again", 90)
    end
end

------------------------------------------------------------
-- Reset and physics
------------------------------------------------------------
local function reset()
    pl = PL[curPl]
    G = pl.G
    camDist = pl.cam * CAMM[camDi]
    p = {x = 0, y = G, z = -50, yaw = 0, pitch = 0, roll = 0, speed = 0, thr = 0,
         vy = 0, gh = 0, fl = 0, fuel = pl.fuel or 0}
    local st = pl.start
    if st then
        p.y, p.speed, p.pitch = st.alt, st.speed, st.pitch or 0
    end
    crashed, paused, showHelp, crashMsg = false, false, true, ""
    trail, trailT = {}, 0
    camYaw, camSP = 0, p.pitch
    gFrames = 99
    updateCam(1, true)
end

local function crash(msg)
    crashed = true
    crashMsg = msg
    p.speed = 0
    p.vy = 0
    p.fl = 0
end

local function step(dt)
    local gh0 = p.gh
    local onGround = pl.gear and p.y <= gh0 + G + 0.05

    -- top speed depends on altitude (thin air)
    local u = max(0, p.y) / pl.altFull
    if u > 1 then u = 1 end
    local vmax = pl.vsl + (pl.valt - pl.vsl) * (u ^ pl.e)

    local thr = p.thr
    if pl.fuel then
        if p.fuel <= 0 then
            thr = 0
        else
            p.fuel = max(0, p.fuel - thr * dt)
        end
    end
    p.fl = thr

    local v = p.speed
    local ratio = v / vmax
    local a = pl.T * (thr - ratio * ratio) - pl.lin * (1 - thr) * v - pl.grav * sin(p.pitch)
    if onGround then a = a - 3 end
    p.speed = max(0, v + a * dt)
    propA = propA + dt * (8 + thr * 70)

    -- stall
    local sink = 0
    if not onGround and p.speed < pl.stall then
        p.pitch = p.pitch - 0.8 * dt
        sink = (pl.stall - p.speed) * 0.6
    end
    p.pitch = max(-1.45, min(1.45, p.pitch))

    -- turning (turn rate drops with speed)
    if not onGround then
        local w = min(pl.w0, pl.K / max(p.speed, 1))
        p.yaw = p.yaw + sin(p.roll) * w * dt
    end

    local vh = p.speed * cos(p.pitch)
    p.vy = p.speed * sin(p.pitch) - sink
    local rolling = onGround and not (p.speed >= pl.rot and p.pitch > 0.05)
    if rolling then
        p.vy = 0
        p.pitch = max(0, min(0.35, p.pitch))
        p.roll = 0
    end

    p.x = p.x + vh * sin(p.yaw) * dt
    p.z = p.z + vh * cos(p.yaw) * dt

    local gh1 = terrainH(p.x, p.z)
    local tv = (gh1 - gh0) / dt
    p.gh = gh1

    if rolling then
        p.y = gh1 + G
        if tv > 25 and p.speed > 20 then
            crash("Hit a hillside!")
            return
        end
    else
        p.y = p.y + p.vy * dt
        if p.y <= gh1 + G then
            local rel = p.vy - tv
            local slopeAng = atan(tv / max(vh, 5))
            if (not pl.gear) or rel < -pl.maxSink or abs(p.roll) > 0.4 or
               (p.pitch - slopeAng) < -0.25 then
                p.y = gh1 + G
                if gh1 <= WL + 0.01 then
                    crash("Crashed into the water!")
                else
                    crash("CRASHED into the ground!")
                end
                return
            else
                p.y = gh1 + G
                p.pitch = max(p.pitch, 0)
                p.roll = p.roll * 0.5
            end
        end
    end

    -- obstacles (only checked when low enough to matter)
    local agl = p.y - G - gh1
    local rad = pl.rad
    for cls = 1, 3 do
        if agl < OBS[cls] then
            local cs = CELLS[cls]
            local ci, cj = floor(p.x / cs), floor(p.z / cs)
            for i = ci - 1, ci + 1 do
                for j = cj - 1, cj + 1 do
                    local c = getCellC(cls, i, j)
                    for q = 1, #c.bs do
                        local b = c.bs[q]
                        if abs(p.x - b.x) < b.w + rad and abs(p.z - b.z) < b.w + rad and
                           p.y - G < b.gy + b.h then
                            crash("Hit a building!")
                            return
                        end
                    end
                    if cls == 1 then
                        for q = 1, #c.ts do
                            local t = c.ts[q]
                            if abs(p.x - t.x) < rad and abs(p.z - t.z) < rad and
                               p.y - G < t.gy + t.h then
                                crash("Hit a tree!")
                                return
                            end
                        end
                    end
                end
            end
        end
    end

    -- exhaust trail
    trailT = trailT + dt
    if trailT > 0.07 then
        trailT = 0
        if p.y > gh1 + G + 3 and p.speed > 20 then
            setPlaneTrig()
            local tx, ty, tz = rot(0, 0, -pl.tail)
            trail[#trail + 1] = {p.x + tx, p.y + ty, p.z + tz}
            if #trail > 14 then table.remove(trail, 1) end
        elseif #trail > 0 then
            table.remove(trail, 1)
        end
    end
end

-- fast aircraft are stepped in smaller pieces so they cannot tunnel through terrain
local function update(dt)
    if not (crashed or paused) then
        local n = ceil(p.speed * dt / 30)
        if n < 1 then n = 1 elseif n > 6 then n = 6 end
        local h = dt / n
        for _ = 1, n do
            step(h)
            if crashed then break end
        end
    end
    updateCam(dt, false)
end

------------------------------------------------------------
-- TI-Nspire events
------------------------------------------------------------
function on.construction()
    MODELS[1], MODELS[2], MODELS[3] = buildProp(), buildF18(), buildX43()
    setQuality(1)
    curPl = 1
    reset()
    lastT = timer.getMilliSecCounter()
    timer.start(0.03)
end

function on.timer()
    local now = timer.getMilliSecCounter()
    local dt = (now - lastT) / 1000
    lastT = now
    if dt > 0.1 then dt = 0.1 end
    if dt <= 0 then dt = 0.03 end
    update(dt)
    platform.window:invalidate()
end

function on.paint(gc)
    frame = frame + 1
    W, H = platform.window:width(), platform.window:height()
    CX, CY = W / 2, H / 2

    cYw, sYw = cos(camYaw), sin(camYaw)
    cPt, sPt = cos(camPitch), sin(camPitch)
    setPlaneTrig()
    gearDown = (p.y - G - p.gh) < 8 or p.speed < pl.stall * 1.5

    prepareFrame()
    drawBackground(gc)
    for k = NRING, KMIN, -1 do
        drawRing(gc, k)
    end
    drawRunway(gc)
    drawShadow(gc)
    drawPlane(gc)
    drawTrail(gc)
    drawHUD(gc)
end

function on.arrowKey(key)
    if crashed or paused then return end
    local sgn = invert and -1 or 1
    local onGround = pl.gear and p.y <= p.gh + G + 0.05
    local ps, rs = pl.pstep, pl.rstep

    if key == "up" then
        p.pitch = min(1.2, p.pitch + ps * sgn)
    elseif key == "down" then
        p.pitch = max(-1.2, p.pitch - ps * sgn)
    elseif key == "left" then
        if onGround then
            if p.speed > 1 then p.yaw = p.yaw - 0.04 end
        else
            p.roll = max(-1.2, p.roll - rs)
        end
    elseif key == "right" then
        if onGround then
            if p.speed > 1 then p.yaw = p.yaw + 0.04 end
        else
            p.roll = min(1.2, p.roll + rs)
        end
    end
    platform.window:invalidate()
end

function on.charIn(ch)
    if ch == "+" or ch == "=" then
        p.thr = min(1, p.thr + 0.1)
        showHelp = false
    elseif ch == "-" then
        p.thr = max(0, p.thr - 0.1)
    elseif ch == "c" then
        p.roll = 0
        p.pitch = 0
    elseif ch == "i" then
        invert = not invert
    elseif ch == "v" then
        camDi = camDi % #CAMM + 1
        camDist = pl.cam * CAMM[camDi]
    elseif ch == "g" then
        setQuality(qLevel % #QL + 1)
    elseif ch == "p" then
        curPl = curPl % #PL + 1
        reset()
    elseif ch == "r" then
        reset()
    end
    platform.window:invalidate()
end

function on.enterKey()
    paused = not paused
    platform.window:invalidate()
end

function on.escapeKey()
    reset()
    platform.window:invalidate()
end
