# No-fly areas

Places the plane keeps out of: trees, houses, a road, the neighbour's garden.
Drawn on **Developer → Flight plan & no-fly areas**, before the flight, and flown
round by the plane itself in every mission.

## Drawing them

Choose **No-fly areas** above the map. A click is a tree, a drag a row of trees or
a house (a line with a distance round it). Drag an area to move it; the table sets
its place, the distance round it and its height. Height 0 means at any height,
otherwise the plane may pass more than 4 m above it. Up to 12.

They are measured from the **dongle**, like the points of a plan, with magnetic
north. Put the dongle at the same place each time, or draw them again. **Save**
keeps the areas of a field under a name. In the simulator one button takes over the
simulated trees and houses.

**Send to the plane** sends the areas, then the plan if there is one. The plane
takes them only whole, with the right checksum and disarmed, and forgets them when
switched off; the checklist shows whether it has the ones on the page.

## What the plane does

Ten times a second it works out where the autopilot's next 5 s lead. If that comes
within `nofly_margin_m` (8 m, plus what the position is uncertain beyond 3 m) of an
area, it takes the nearest course past it that is clear for 8 s, keeps to that side,
and goes back to its route once that is clear for 7 s. Bank up to 30°. From 120 to 180 m away from the dongle the margin grows by 12 m.
A flight plan's path goes round the areas from the start; this is for when it leaves it.

A plan's point in an area, or within the margin of one, is refused by the page: the
plane could never reach it. A leg or circle through one is pointed out.

**It cannot keep out of them**

* in the first seconds of the climb, and when it has lost its position: the page then
  says the areas are not watched. Until it is clear on which side of the path the
  dongle is, it keeps out of the areas as seen from **both** possible places; that
  covers the right one about 9 times in 10;
* on the final approach, and gliding without the motor: it lands where it can;
* below 5 m, and during an obstacle avoidance (8 s);
* when you fly by hand: you are warned 25 m before an area and inside it.

So the runway, the climb-out and the approach must be clear by themselves.

## Return and land

**Return & land** (command bar, two clicks; console `return`) ends whatever mission
is flying. The plane takes over, from the pilot too, goes to circling height, joins
the landing pattern from where it is, round the no-fly areas, and lands on the runway
with the motor on. A climb is finished first. It does not wait for the runway to be
confirmed: then it lands at this flight's take-off point. Without a usable position it
flies the old circuit by heading and time, which from far out does not end at the
runway: take over by hand. **Glide down** remains for when something is broken: motor
off, down now.

## Commands and telemetry

`nofly new N`, `nofly I N1/E1/N2/E2/R/TOP` (metres from the dongle, magnetic north),
`nofly ok CHECKSUM`, `nofly clear`; `return`. Telemetry `NFZ`
([telemetry-protocol.md](telemetry-protocol.md)).

## Results (simulators)

* Point mass, 216 flights past one, two or three areas from all sides at 10-17 m/s:
  never closer than 8.0 m, all reached the place behind.
* JSBSim with wind, turbulence and the navigation's own errors (5-13 m at worst), 26
  flights: plans never closer than 5 m, orbits 11 m.
* Browser simulator, 5 flights: nearest 1.0 m. The margin is eaten up by the
  position error, so draw areas a little larger than the tree.
* `return` from a plan or an orbit: on the ground 50-80 s later in calm air, within
  2.5 m of the centre line.

`tests/test_main.cpp` (testNoFly), `tests/test_plan.js`, regression scenarios
`nofly_*` and `return_*`.
