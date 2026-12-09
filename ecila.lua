-- Ecila, a small exact-pair reference model. Lua 5.1+.
-- new{io=P, random=N, seed=S} creates P I/O gears and N extra gears.
-- Port IDs are 1..P. All gears have unit radius and inertia and start with
-- seeded uniform angular speeds in [-spread, spread]. Ports evolve freely.
-- Every unordered pair meshes with the same nonnegative strength.
local Ecila = {}
local Net = {}
Net.__index = Net

local function finite(x)
    return type(x) == "number" and math.abs(x) < math.huge
end

local function count(x)
    return finite(x) and x >= 0 and x == math.floor(x)
end

function Ecila.new(options)
    local ports, extra = options.io, options.random or 0
    assert(count(ports) and count(extra) and ports + extra > 0, "invalid gear counts")
    local sigma = options.sigma or 0.25
    local strength = options.strength or 1
    local spread = options.spread or sigma
    local seed = options.seed or 1
    assert(finite(sigma) and sigma > 0, "sigma must be positive")
    assert(finite(strength) and strength >= 0, "invalid strength")
    assert(finite(spread) and spread >= 0, "invalid initial speed spread")
    assert(count(seed) and seed >= 1 and seed < 2147483647, "invalid seed")

    local net = setmetatable({
        ports = ports, sigma = sigma, strength = strength,
        speed = {}, angle = {}, force = {}, torque = {}, lastDrive = {}
    }, Net)
    for i = 1, ports + extra do
        seed = (seed * 16807.0) % 2147483647
        net.speed[i] = (2 * seed / 2147483647 - 1) * spread
        net.angle[i] = 0
        net.lastDrive[i] = 0
        net.torque[i] = 0
    end
    return net
end

local function checkPort(net, port)
    assert(count(port) and port >= 1 and port <= net.ports, "unknown I/O port")
end

-- Every gear is observable. External pushes and drives use the declared ports.
function Net:gearCount()
    return #self.speed
end

local function checkGear(net, i)
    assert(count(i) and i >= 1 and i <= #net.speed, "unknown gear")
end

function Net:read(i)
    checkGear(self, i)
    return self.speed[i]
end

-- Signed torque on either endpoint, evaluated from current speeds.
local function pairTorque(net, i, j)
    local mismatch = net.speed[i] + net.speed[j]
    local scaled = mismatch / net.sigma
    local legality = math.exp(-scaled * scaled)
    return -net.strength * legality * mismatch, mismatch, legality
end

function Net:link(i, j)
    checkGear(self, i)
    checkGear(self, j)
    assert(i ~= j, "a link needs two distinct gears")
    local torque, mismatch, legality = pairTorque(self, i, j)
    return { torque = torque, mismatch = mismatch, legality = legality,
             strength = self.strength }
end

function Net:meshTorque(i)
    checkGear(self, i)
    local total = 0
    for j = 1, #self.speed do
        if j ~= i then total = total + pairTorque(self, i, j) end
    end
    return total
end

-- Fresh snapshot. driveTorque is queued for the next positive-duration step.
-- lastDriveTorque is the external torque used throughout the last such step.
-- angle is unwrapped and starts at zero. Radius and inertia are both one.
function Net:inspect(i)
    local mesh = self:meshTorque(i)
    local drive = self.torque[i]
    return { angle = self.angle[i], speed = self.speed[i], meshTorque = mesh,
             driveTorque = drive, lastDriveTorque = self.lastDrive[i],
             netTorque = mesh + drive, acceleration = mesh + drive }
end

-- An instantaneous angular impulse. Unit inertia gives delta speed = impulse.
function Net:push(port, impulse)
    checkPort(self, port)
    assert(finite(impulse), "invalid impulse")
    self.speed[port] = self.speed[port] + impulse
end

-- Torques add and last for the next positive-duration step only.
function Net:drive(port, torque)
    checkPort(self, port)
    assert(finite(torque), "invalid torque")
    self.torque[port] = self.torque[port] + torque
end

-- Synchronous Euler using all pair forces from the same snapshot.
-- maxDt optionally tightens the internal step cap for greater accuracy.
function Net:step(duration, maxDt)
    assert(finite(duration) and duration >= 0, "invalid duration")
    assert(maxDt == nil or (finite(maxDt) and maxDt > 0), "invalid maxDt")
    if duration == 0 then return end
    local speed, force = self.speed, self.force
    local n = #speed
    local rate = 2 * self.strength * (n - 1)
    local cap = math.min(maxDt or duration, rate > 0 and 1 / rate or duration)
    local steps = math.max(1, math.ceil(duration / cap))
    local dt = duration / steps
    for tick = 1, steps do
        for i = 1, n do force[i] = self.torque[i] end
        for i = 1, n - 1 do
            for j = i + 1, n do
                local torque = pairTorque(self, i, j)
                force[i] = force[i] + torque
                force[j] = force[j] + torque
            end
        end
        for i = 1, n do
            local oldSpeed = speed[i]
            speed[i] = oldSpeed + dt * force[i]
            self.angle[i] = self.angle[i] + dt * (oldSpeed + speed[i]) / 2
        end
    end
    for i = 1, self.ports do
        self.lastDrive[i] = self.torque[i]
        self.torque[i] = 0
    end
end

return Ecila
