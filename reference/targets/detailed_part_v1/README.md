# Detailed part v1

The part for Stage 4 of [`docs/roadmap.md`](../../../docs/roadmap.md): a
detailed part bigger than one view, about half the chassis long, whose
dimensions can be checked without the scanner. It is 300 x 64 x 16 mm when
assembled, in two halves so that each print fits a 180 mm bed.

| File | What it is |
| --- | --- |
| [`detailed-part-v1-a.stl`](detailed-part-v1-a.stl) | the half from x = -150 to the joint, with the tongue (158 x 64 x 16 mm) |
| [`detailed-part-v1-b.stl`](detailed-part-v1-b.stl) | the half from the joint to x = 150, with the notch (150 x 64 x 16 mm) |
| [`detailed-part-v1-splice.stl`](detailed-part-v1-splice.stl) | the plate screwed across the joint (44 x 52 x 3 mm) |
| [`detailed-part-v1.json`](detailed-part-v1.json) | every feature's position and size, and the dimensions to measure |
| [`generate.py`](generate.py) | writes the four files above from named sizes |

## What is on it

Seen from above, the rail is the far long edge (+y) and the joint is in the
middle:

```text
 x = -150                          0                           +150
 +--------------------------------rail (16 mm)--------------------+
 |e| boss  |r| boss  |r| block  |r|  holes  | land | block |r| boss |r| holes |e|
 |n| hole  |i| holes |i| pocket |i|  2-3 mm | +    | pocket|i| holes|i| steps |n|
 |d|       |b|       |b| boss   |b|  fin    |splice| slot  |b|      |b|       |d|
 +--lip (6 mm)---+                                          +---lip (10 mm)---+
```

- a 3 mm plate, the thin plate a chassis is made of;
- a 16 mm rail along one side, a 6 mm lip and a 10 mm lip on the other, and
  an end wall at each end (10 and 12 mm) to measure the length between;
- five ribs 1.2, 2, 3, 1.5 and 2 mm thick and 6 to 16 mm tall, and a fin
  0.8 mm thick;
- two blocks with pockets 7 and 4 mm deep, and three steps (6, 9, 12 mm);
- five bosses 8 to 14 mm across with bores of 2.5 to 6 mm;
- through holes of 2, 2.5, 3, 4, 5 and 6 mm in the plate, one of 4 mm through
  a 10 mm block, and a 20 x 6 mm slot.

Nothing repeats along the length, so a registration that slid the part along
itself would match nothing.

## Print it

- each STL as it is, in millimetres at 100%, flat on the bed, no supports;
- white or matte light filament, 0.4 mm nozzle, 0.12 to 0.16 mm layers, three
  perimeters or more;
- do not sand, fill or scale it.

## Put it together

1. Lay the two halves on a flat surface, rails on the same side, and push the
   tongue of A into the notch of B until the joint faces meet.
2. Lay the splice plate on the two raised lands.
3. Drive four M3 x 10 screws through the plate into the 2.7 mm pilot holes.
   They cut their own thread; stop when the plate is held, not when the
   screw is tight.

## Measure it

The STL is the design; the print is the reference only once it has been
measured. The manifest's `checks` list names 78 dimensions and the tool for
each: the assembled length with a steel rule, heights and depths with the
calipers' depth rod from the plate beside the feature, the rest with the
calipers' jaws, and bores under 3 mm with drill shanks as pin gauges. All but
the two single-piece lengths are read from a scan under the same name by
[`tools/stage4_score.py`](../../../tools/stage4_score.py), so each measured
value replaces the design value for that reading and the rest stay judged
against the design. Readings go in a dated record under `prints/`, as for
`reconstruction_v1`.
