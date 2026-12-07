# IQ10 GraspScout Sidecar

## At a glance

On the IQ10, the IQ10 demos (`Order Fulfillment Demo (IQ10)` and its Shopping List favourite) get their pick points from GraspScout's trial server, which the `GetPointsFromGraspScout` Behavior calls on loopback. The server runs in the `sidecar_graspscout` service of the workspace [`docker-compose.yaml`](../docker-compose.yaml), started with the stack when its compose profile is active. It is GraspScout's own trial server with its SAM3 stage and its matcher stage sent to the [SAM3 NPU sidecar](iq10_sam3_npu_sidecar.md): SAM3 through `SegmentText`, the matcher through `EmbedCrops`.

```mermaid
flowchart LR
  subgraph runtime["Runtime container"]
    bt["Plan Shelf Pick"] --> gp["GetPointsFromGraspScout"]
    bt --> gm["GetSam3Masks"]
  end
  subgraph gs["sidecar_graspscout container (host user)"]
    srv["serve_npu.py<br/>GraspScout trial server"]
  end
  subgraph npu["sidecar_sam3 container (root)"]
    seg["SegmentText"]
    emb["EmbedCrops"]
  end
  gp -- "HTTP on loopback" --> srv
  srv -- "SAM3 (DDS)" --> seg
  srv -- "matcher crops (DDS)" --> emb
  gm -- "SAM3 (DDS)" --> seg
```

## Why this shape

- **A compose service beside `sidecar_sam3`, not a container started by hand.** It started as a `docker run` from a script on the board, which had to be run after every power-on, and a demo started without it failed every pick. As a profile-gated dependency of `runtime` it comes up with `moveit_pro run`, with the same `required: false` pattern as `sidecar_sam3`, so nothing changes on machines without the profile.
- **The image's own entrypoint, not a hand-made DDS setup.** `sidecar_sam3` skips the entrypoint because it runs as root. GraspScout needs no root (it never touches the NPU itself), so it extends `base` and keeps the entrypoint, which creates the host user, sources the workspace (for `shelf_stocking_msgs` and `sam3_npu_msgs`) and writes the same DDS config the Runtime uses.
- **SAM3 and the matcher on the sidecar, not in the server.** On the board's CPU, GraspScout's own SAM3 is most of the detection time. Sending the same prompt on the same frame as `Plan Shelf Pick` lets the sidecar run one pass for both callers. The matcher cannot reach this NPU through ONNX Runtime (see the SAM3 sidecar doc), so it goes to the root sidecar too.
- **The server code stays host files.** `serve_npu.py` and its backends wrap GraspScout's trial package, and neither is in git. The service only names where they are (`GRASPSCOUT_DIR`), as `sidecar_sam3` does with its models.

## Notes and gotchas

- **`GRASPSCOUT_DIR` (default `~/graspscout_npu`) holds three folders.** `server/` (the NPU launcher and backends), `trial/` (GraspScout's trial package, `GRASPSCOUT_ROOT`) and `models/` (the SAM3 ONNX files the trial package's preflight checks for; with the sidecar they are not run). On `iq10-fanuc` the same files are `~/graspscout_npu_crop`, `~/GraspScout_trial_pickspots_crop` and `~/graspscout_npu_eval/models`.
- **Only one GraspScout server can hold the port.** `iq10-picknik-02` also has an older host GraspScout install (`~/graspscout`, run by the system unit `graspscout.service` through ONNX Runtime's QNN plugin and a board adapter). While that unit runs, this service fails to bind and stops after its retries, and the Behaviors silently talk to the host one instead. Stop one of them; do not run both.
- **The mount is read-write.** The trial package writes its model view under its own folder at start.
- **The port is the Behaviors' default.** The server's `--port` and the `graspscout_port` default of the shared Objectives must agree; change both or neither.
- **A blackout must cut SAM3's masks, not the image.** The launcher blacks out the lower part of the frame on SAM3's masks, so the image it sends matches `Plan Shelf Pick`'s and the pass is shared. Cutting the image itself makes every request a cache miss, silently.
- **`--matcher-service` needs the matcher model in the SAM3 sidecar.** Without `graspscout_matcher_b8.bin` in `SAM3_NPU_DIR`, `EmbedCrops` is not served and the matcher calls fail. Drop the flag to run the matcher on the CPU.
- **It keeps running when the CLI stops the stack,** like `sidecar_sam3`: the CLI stops `runtime` and `drivers` by name. `moveit_pro down` stops it. Recreate it after changing the host files or rebuilding the message packages.
- **The healthcheck reads GraspScout's `/health`.** A container that is up but not healthy has failed its preflight (a missing model or checkpoint) or is still loading.
- **Licence of the host files is not recorded here.** GraspScout's trial package carries no licence file. It is not redistributed from this repo; check before shipping it in an image.
