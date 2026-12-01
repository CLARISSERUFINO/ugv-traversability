# UGV terrain traversability

Estimates how hard a stretch of terrain is for a small UGV to cross, from the robot's
own stereo camera, with labels built from the robot's physical response (proprioceptive
ground truth) and a hierarchical fuzzy system. Fuzzy Logic course work, PUC-Rio.

The specification is [docs/specification.md](docs/specification.md).

Existing systems used as they are:

- `dji-relay`: live video and telemetry of the overhead DJI Mini 3 Pro to the PC.
- `ssl-aggregator`: capture of the robot telemetry, SSL-Vision detections and the
  drone data into PostgreSQL, and the time-alignment analysis.

This repository holds the new parts: the logger on the robot's Raspberry Pi 5 (stereo
camera and robot telemetry), the analysis that builds the label, and the models.
