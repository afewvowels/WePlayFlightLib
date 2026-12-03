-- The invisible projectile that carries coasting drones (see "Coasting" in flight.lua).
-- It draws nothing and hits nothing: the drone's own render objects are attached to it,
-- and the engine moves them along a straight line with no Lua running each tick.
data:extend({
  {
    type = "projectile",
    name = "wp-flight-carrier",
    flags = { "not-on-map" },
    hidden = true,
    acceleration = 0,
    hit_collision_mask = { layers = {} },
  },
})
