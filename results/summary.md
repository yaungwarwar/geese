# Geese SITL test results

speedup 10x, ArduCopter SITL + scripts/geese.lua

## patrol: Normal patrol

| check | result | detail |
|---|---|---|
| one full lap in AUTO | PASS | modes in the air: ['AUTO'] |

![patrol](map_patrol.png)

## smoke: Smoke at Tank B

| check | result | detail |
|---|---|---|
| alarm -> GEESE mode | PASS | after 0.3 s |
| circle radius 15 m | PASS | 14.6-15.6 m over 63 s |
| inspection altitude 25 m | PASS | 25.0-25.6 m |
| photos (2 laps x 8) | PASS | 16 camera triggers |
| height above the tanks >= 10 m | PASS | lowest 14.6 m above a tank roof |
| patrol resumed | PASS | mission item 3 -> 4 |

![smoke](map_smoke.png)

## battery: Battery forecast (GEESE)

| check | result | detail |
|---|---|---|
| smoke alarm during the return is ignored | PASS | message seen, kept flying home |
| battery forecast triggered GEESE return | PASS | at 308 s |
| landed at the port | PASS | 0.2 m from the port |
| landed with >= 20 % reserve | PASS | 24.4 % left (977 mAh) |

![battery](map_battery.png)

## fixed20: Stock rule: RTL at 20 % left

| check | result | detail |
|---|---|---|
| (comparison) GEESE stayed off | PASS | no GEESE battery return in this run |
| (comparison) stock RTL at 20 % left | PASS | landed 0.0 m from the port with 0.9 % left |

![fixed20](map_fixed20.png)

## gps: GPS lost near the tanks

| check | result | detail |
|---|---|---|
| GPS lost -> stock EKF failsafe LAND | PASS | after 7.8 s |
| landed safely | PASS | at N114 E-62 (position estimate) |

![gps](map_gps.png)

## operator: Operator takes over during an inspection

| check | result | detail |
|---|---|---|
| operator took control message | PASS |  |
| script does not take the drone back | PASS | modes in the 30 s after: ['LOITER'] |
| drone holds position in LOITER | PASS | moved 0.0 m, altitude 24.1-24.1 m in the last 20 s |

![operator](map_operator.png)

## Battery: forecast vs fixed 20 % rule

![battery](battery_compare.png)
