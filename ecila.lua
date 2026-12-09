-- Ecila, a small exact-pair reference model. Lua 5.1+.
-- new{io=P, random=N, seed=S} creates P accessible gears and N extra gears.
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
        speed = {}, force = {}, torque = {}
    }, Net)
    for i = 1, ports + extra do
        seed = (seed * 16807.0) % 2147483647
        net.speed[i] = (2 * seed / 2147483647 - 1) * spread
        net.torque[i] = 0
    end
    return net
end

local function checkPort(net, port)
    assert(count(port) and port >= 1 and port <= net.ports, "unknown I/O port")
end

function Net:read(port)
    checkPort(self, port)
    return self.speed[port]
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
                local mismatch = speed[i] + speed[j]
                local scaled = mismatch / self.sigma
                local pull = self.strength * math.exp(-scaled * scaled) * mismatch
                force[i] = force[i] - pull
                force[j] = force[j] - pull
            end
        end
        for i = 1, n do speed[i] = speed[i] + dt * force[i] end
    end
    for i = 1, self.ports do self.torque[i] = 0 end
end

return Ecila
