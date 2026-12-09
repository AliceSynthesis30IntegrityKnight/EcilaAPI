local ecila = require("ecila")
local net = ecila.new { io = 2, random = 32, seed = 42 }

net:push(1, 0.10)        -- Add a one-time speed change
net:step(0.05)           -- Let all gears interact
print(net:read(1), net:read(2))

net:drive(2, 0.30)       -- Apply torque throughout the next step
net:step(0.05)
print(net:read(2))       -- Actual speed after drive and interaction
