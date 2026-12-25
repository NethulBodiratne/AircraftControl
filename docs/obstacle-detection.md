# Obstacle detection

A neural network on the ground station's computer looks at the live picture for
trees, buildings, poles, vehicles, people and fences; the avoidance planner works
with what it finds ([ground-station.md](ground-station.md), "Obstacle avoidance").

## How it works

1. **Newest picture**, 512 x 288. One at a time: what comes meanwhile is left out,
   so nothing waits in a queue.
2. **Turned level** with the plane's bank angle from the telemetry. Networks learn
   from level photos and see badly in banked ones (table below).
3. **The network** (BiSeNet-M) says for each of 128 x 72 cells: sky, ground or one of
   six kinds of obstacle.
4. **Distance** (`obstacles.js`): an obstacle stands on the ground, so the angle down
   to its foot and the plane's height give how far away it is. A trunk or post is
   followed down to its foot even where the network is only half sure; otherwise the
   crown's lower edge would be taken for the foot, up to 1.7 times too far.
   The angle is measured **from the horizon in the picture**, not from the attitude
   in the telemetry: at 8 m height one degree makes a tree 200 m away look 100 m away.
   Behind trees, where no horizon is to be seen, the ground and the sky still limit it.
5. **Followed on the ground** from picture to picture and averaged. It counts from
   the second picture on; a large one the network is sure of counts at once.
6. **Patches of ground** (a runway, a road, a field's edge) are sometimes taken for a
   building. One that lies wholly below the horizon and seems to grow as the plane
   comes nearer is flat: something upright keeps its height. It is left out unless it
   was seen well and from more than 25 m. On the landing the runway itself is left out,
   below 4 m everything but people and vehicles.
7. **The warning** comes under 8 s before the obstacle, after 0.6 s of being in the way;
   at once under 4 s.

## Which network

233 photos of the CamVid test set (streets with trees, buildings, poles, people),
512 x 288, one core of a 2.6 GHz server processor. "Found" and "right": share of the
obstacle area found, and of what was reported that was right.

| Network | Kind | Found | Right | Time | Size | Licence |
|---|---|---|---|---|---|---|
| YOLO26n (COCO) | boxes | 15 % (trees 2 %, buildings 3 %) | - | 24 ms | 10 MB | AGPL |
| BiSeNet-M (ADE20K) | every pixel | 94 % | 99 % | 74 ms | 12 MB | MIT |
| BiSeNet-M (COCO-Stuff) | every pixel | 97 % | 96 % | 76 ms | 12 MB | MIT |
| BiSeNetV2 (ADE20K) | every pixel | 95 % | 98 % | 108 ms | 10 MB | MIT |
| BiSeNetV1 (COCO-Stuff) | every pixel | 96 % | 96 % | 145 ms | 52 MB | MIT |
| YOLO26n-sem (ADE20K) | every pixel | 96 % | 98 % | 139 ms | 6 MB | AGPL |
| YOLO26s-sem (ADE20K) | every pixel | 96 % | 98 % | 182 ms | 25 MB | AGPL |
| **Ours: BiSeNet-M fine-tuned** | every pixel | **98 %** | **96 %** | 75 ms | 12 MB | MIT |
| **The same in 8 bits, for the CPU** | every pixel | **97 %** | **96 %** | 59 ms | 3.5 MB | MIT |
| Depth Anything V2 small | depth | not measured | | 691 ms | 99 MB | Apache |
| MiDaS small | depth, no metres | not measured | | 85 ms | 67 MB | MIT |

(The 8-bit row: every second photo.)

* **Box detectors** (YOLO26n; also YOLOX and NanoDet, only timed: 18-62 ms) are the
  usual choice and the fastest, but they know the 80 COCO kinds of thing, and tree,
  building and pole are not among them.
* **Depth networks**: the one that gives metres is nine times slower; the other gives
  no metres. The plane knows its height, so the foot of an obstacle gives the
  distance without one. Their accuracy was not measured (the photos have no depths).
* **BiSeNet-M** was the fastest that sees trees and buildings, with a free licence.
  Fine-tuning (1000 steps, photos and simulator pictures) was needed for the
  simulator's plain drawing and helped with poles in photos (28 instead of 11 % overlap).

**Banked pictures**, overlap of the obstacle area on 59 photos:

| BiSeNet-M (ADE20K) | level | 15° | 30° |
|---|---|---|---|
| as they come | 93 % | 91 % | 81 % |
| turned level first | 93 % | 92 % | 92 % |

## How well it works (simulator only)

200 pictures from fields it was not trained on, 8-bit network, one picture each:

| Trees | Found | Distance, middle 80 % |
|---|---|---|
| under 30 m | 11 of 11 | -6 to +33 % |
| 30-60 m | 48 of 48 | -16 to +12 % |
| 60-90 m | 61 of 70 | -15 to +14 % |

15 of 275 reports were false; of large ones it was sure of, 2 of 188. Too few
buildings (3) and poles (1) stood near enough to say anything. Fences were not found.

**Flown at a tree** 75-105 m from the take-off point, automatic avoidance on, 25
fields: without avoidance 18 crashes, with the network 3, all three while the
(two-core, busy) test computer took 380-450 ms a picture; most took 220-360 ms. Seven
fields happen to miss the tree by themselves.

**False warnings** (25 Dec, 14 recorded browser-simulator flights, 4160 samples of
0.2 s, scored against what was really there). Before: 152 false in 2979 samples of the
first 11 flights; one in twenty moments, on fields where nothing was in the way. After:
5 in all 14. Of 50 moments with a tree, house or pole less than 7 s ahead 48 were
announced (before 50); the two missing came one step later. Three causes:

* the plane's own pitch was up to 12° off after the climb, because braking looks like
  a pitch angle to the accelerometer. Corrected in the flight code
  (`attitude_estimator.cpp`), 1° now; the horizon in the picture brings it to 0.1°;
* the foot of far things was followed one cell too far down: half the distance;
* patches of ground, above all the runway on the approach.

## Limits

* **No picture from this plane has been through it.** The photos are from a car, the
  rest is drawn. Record the first flights and train again (`tools/obstacle_net`).
* Speed decides: at 13 m/s an escape needs about 45 m. The answer has 300 ms from
  camera to list; the vision pipeline turns red above that.
* It starts 1 m above the ground: lower, the foot of an obstacle says nothing about
  its distance.
* Thin things (wires, bare branches, thin poles, fences) are mostly missed.
* Rising ground is not an obstacle to it; distances assume level ground.
* The GPU way was tested with an imitated GPU (99 % of the cells the same as on the
  CPU), the NPU way not at all: no such computer here.
