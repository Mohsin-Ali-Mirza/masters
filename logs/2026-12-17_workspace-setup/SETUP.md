# How the `~/ws` grc_meta / BDD / motion-spec workspace was made to work

Date: 2026-12-17. Machine: Ubuntu 24.04 with ROS 2 Jazzy, shell bash.
Result: the `collab_icra` sim demo runs end to end. The simulation starts, the BDD process starts,
and after the trigger the FSM reaches `S_DONE` and the BDD result is **TRUE**.
That first passing run is
`generation/collab_icra_sim_near_left/20261217T100918999495Z/runs/run-20261217T101337465559Z`.

This file was written afterwards, from the session transcript. Commands are the ones actually run,
with paths shortened.

---

## TL;DR: why the instructions did not work as given

- `grc_meta` was last updated on 2026-09-07. It pins branches that have since moved, not commits.
  A fresh clone therefore pulls versions of the repos that no longer fit each other.
- On top of that, motion-spec's history was squashed upstream. The version that matches grc_meta
  (commit `b49a3af`, 2026-09-07) **no longer exists on GitHub**. The only surviving copy was in
  `~/old_ws`.
- **The fix:** pin every repo to the exact commit in `~/old_ws`, rebuild cleanly, and fix four
  Python packages in the venv.

---

## 1. Follow the grc_meta instructions (partly worked)

```bash
# prerequisites checked: ROS 2 Jazzy, SSH key on GitHub, uv, vcs, colcon, rosdep
mkdir -p ~/ws/src && cd ~/ws
git clone git@github.com:secorolab/grc_meta.git src/grc_meta
mkdir -p generation && touch generation/COLCON_IGNORE
export MOTION_SPEC_GEN=$HOME/ws/generation
cd ~ && ws/src/grc_meta/script-setup ws jazzy
```

- **First run:** GitHub dropped the SSH connection while cloning `motion-spec-dsl`, so the setup
  stopped. I reran the same command and it got through: 22 repos, rosdep, venv, colcon build of
  15 packages.
- The shell is bash, so the environment file is `~/ws/setup-grc.bash`, not the `.zsh` the
  instructions mention.
- The last step, `motion-spec setup --prefix`, failed. The motion-spec on `dev` no longer had
  `--prefix`.

**Two blockers remained:**
1. **Version skew.** grc_meta pins `mj_kdl_wrapper` v0.3.17 and the KDL branch
   `feature/achd_fixed_joint`. The motion-spec on `dev` wanted `mj_kdl_wrapper` v0.5.0 and KDL
   `vereshchagin-driver-weighting`, and its generated code calls a KDL function (`setDriverWeights`)
   that exists only on that branch.
2. **The model in the instructions is gone.** `collab_icra_sim.robmot` was removed upstream on
   2026-09-04. It was replaced by `collab_icra_sim_{near,far}_{left,right}.robmot`, which differ
   only in the place spot.

## 2. What I tried first that did NOT work (abandoned)

Each attempt fixed one error and exposed the next:

| Attempt | Result |
|---|---|
| `mj_kdl_wrapper` → v0.5.0 | Build failed: missing KDL function. Reverted. |
| KDL → `vereshchagin-driver-weighting` + `mj_kdl_wrapper` v0.5.0 + full rebuild | Failed first on a stale `orocos_kdl` build cache, so I deleted `build/orocos_kdl`, `build/python_orocos_kdl` and `build/mj_kdl_wrapper`. It then failed because `mj_kdl_wrapper` builds against its **own bundled** KDL in `third_party/`. I updated that copy too and it built. |
| Run the sim with current `dev` motion-spec | Hidden import errors. `rdf-utils`, `coord-dsl` and `scene-dsl` each needed a different branch or commit (`get_pkg_info`, `URI_TIME_TYPE_INSTANT`, scene readers), and no single commit satisfied all users. |
| Local patches to `motion-spec-dsl/rdf/common.py` and `metamodels/time.shacl.ttl` | Got further, but the generator's SHACL validation still rejected the `collab_icra` models: the newer, stricter shapes don't accept these September models. |
| Look for an older upstream motion-spec commit | None: the history was squashed. |

**Conclusion:** upstream `dev` and the `collab_icra` models are no longer compatible. The only
consistent set is the one the dataset was recorded with. All the patches above were reverted.

## 3. What worked: pin everything to the `~/old_ws` snapshot

`~/old_ws` is the user's older workspace. It was only **read**, never changed.

### 3.1 Check out the old_ws commit in every repo

The loop below puts each repo on a local branch `grc-2026-09-07`. For motion-spec it uses
`b49a3af`, the 2026-09-07 commit; for every other repo, the `HEAD` of `~/old_ws`.

```bash
cd ~/ws/src
git -C motion-spec-dsl checkout -- src/motion_spec_dsl/rdf/common.py   # drop my earlier patches
git -C metamodels checkout -- time.shacl.ttl
for r in $(ls ~/old_ws/src); do
  [ -d ~/old_ws/src/$r/.git ] && [ -d $r/.git ] || continue
  [ $r = grc_meta ] && continue
  if [ $r = motion-spec ]; then c=b49a3af; else c=$(git -C ~/old_ws/src/$r rev-parse HEAD); fi
  c=$(git -C ~/old_ws/src/$r rev-parse $c)
  git -C $r cat-file -e $c^{commit} 2>/dev/null || git -C $r fetch -q ~/old_ws/src/$r $c   # fetch from old_ws if GitHub lost it
  git -C $r checkout -q -B grc-2026-09-07 $c
done
git -C metamodels submodule update --init -q
```

- **coord-dsl** refused the checkout, because the untracked `examples/COLCON_IGNORE` was in the
  way. I removed it and repeated the checkout.

The resulting pins (all on branch `grc-2026-09-07`):

| Repo | Commit | Date |
|---|---|---|
| motion-spec | b49a3af | 2026-09-07 |
| motion-spec-dsl | 094eb98 | 2026-09-07 |
| mj_kdl_wrapper | 146c893 (v0.3.17) | 2026-09-07 |
| orocos_kinematics_dynamics | 4cadf46 (`feature/achd_fixed_joint`) | 2026-06-06 |
| bdd_collab_bhv_cpp | 537b08c | 2026-09-07 |
| aruco_perception | 414289e | 2026-09-07 |
| bdd-dsl | dad8a90 | 2026-09-07 |
| bdd_exec_ros2 | a899d7b | 2026-09-07 |
| bdd_ros2_interfaces | ad026f9 | 2026-09-02 |
| robbdd | 07e623e | 2026-09-05 |
| rdf-utils | 28414e6 | 2026-09-05 |
| scene-dsl | 9a585a9 | 2026-09-04 |
| coord-dsl | 80adad6 | 2026-09-02 |
| metamodels | 1309639 | 2026-09-05 |
| rec | e3f22e4 | 2026-08-27 |
| rdflib | 1a2d3beb | 2026-08-23 |
| robif2b | eb97a06 | 2026-09-07 |
| coord2b | 60f9efc | 2026-06-24 |
| kdl_parser | 1883c30 | 2025-07-17 |
| robotiq_driver_noros | f9977fd | 2026-09-01 |
| robotiq_ft | f63b3d8 | 2026-04-07 |
| serial | b293fa8 | 2026-03-27 |

(The four repos patched later for the paper fixes are now on `fix/paper-issues`, a branch created
from these same commits. See `../2026-12-17_fix-bdd-collab-issues/`.)

### 3.2 Fix the KDL copy bundled in mj_kdl_wrapper

`mj_kdl_wrapper/third_party/orocos_kinematics_dynamics` is a shallow clone, so it couldn't fetch
`4cadf46`. I moved it aside and recreated it from the workspace KDL:

```bash
cd ~/ws/src/mj_kdl_wrapper/third_party
mv orocos_kinematics_dynamics <scratch>/bundled_kdl_old
git clone -q ~/ws/src/orocos_kinematics_dynamics orocos_kinematics_dynamics
git -C orocos_kinematics_dynamics checkout -q -B feature/achd_fixed_joint 4cadf46
```

### 3.3 Clean rebuild

```bash
cd ~/ws && source setup-grc.bash
rm -rf build/orocos_kdl build/python_orocos_kdl build/mj_kdl_wrapper src/mj_kdl_wrapper/build
"$GRC" build
# A stale v0.5.0 install was still being picked up, so remove it and rebuild mj_kdl_wrapper:
rm -rf install/mj_kdl_wrapper build/mj_kdl_wrapper src/mj_kdl_wrapper/build
"$GRC" mj                      # -> "mj_kdl_wrapper 0.3.17 installed into ~/ws/install and the venv"
colcon build
# re-point the venv's editable Python packages at the pinned sources (no dependency upgrades):
uv pip install --python .venv/bin/python --no-deps \
  -e src/motion-spec -e src/motion-spec-dsl -e src/coord-dsl -e src/scene-dsl \
  -e src/rdf-utils -e src/bdd-dsl -e src/robbdd -e src/rec -e src/rdflib
```

### 3.4 motion-spec setup and health check

With the old motion-spec, grc_meta's original command works again:

```bash
motion-spec setup --prefix "$GRC_WS"      # BUILD SUCCESSFUL -> ~/ws/bin/stst
motion-spec health --target mujoco        # Summary: 34 good, 0 missing
```

I also made motion-spec write its output to `~/ws/generation`. Its config had `generations`
(plural):

```bash
sed -i 's|^generations = "generations"|generations = "generation"|' motion-spec.config.toml
sed -i 's|MOTION_SPEC_GEN=/home/mohsin/ws/generations|MOTION_SPEC_GEN=/home/mohsin/ws/generation|' setup-motion-spec.bash
```

## 4. Python venv fixes (found by running the demo)

| Problem seen | Cause | Fix |
|---|---|---|
| `motion-spec run` failed with `ModuleNotFoundError` | packages missing from the venv | `uv pip install gitpython packageurl-python zstandard` |
| BDD launch: `object_pose_node` died with `ImportError: numpy.core.multiarray failed to import` | the venv had NumPy 2.x, but Ubuntu's `cv_bridge`/OpenCV were built against NumPy 1.x | `uv pip install "numpy==1.26.4" shapely` |
| SciPy warned or broke with NumPy 1.26 (I tried 1.14.1 first) | SciPy version too new for that NumPy | `uv pip install "numpy==1.26.4" "scipy>=1.16,<1.17"` (→ 1.16.3) |
| `world_pose_node` crashed (segfault) at detector creation | system OpenCV 4.6 has no `cv2.aruco.ArucoDetector`; aruco_perception needs ≥ 4.7 | `uv pip install "opencv-contrib-python-headless==4.10.0.84"` |

All installs were `uv pip install --python ~/ws/.venv/bin/python ...`. Final versions: numpy 1.26.4,
scipy 1.16.3, OpenCV 4.10.0.

**Side effect, discovered later:** after the NumPy downgrade, colcon packages that build Python
message bindings need **one** rebuild with a clean CMake cache. Otherwise the build fails with
`numpy/ndarrayobject.h not found`, because the cache still points at NumPy 2's include path.

```bash
colcon build --packages-select <pkgs> --cmake-clean-cache
```

## 5. Helper script

`~/ws/run-collab-icra.sh` already existed. I changed it to use the variant models:
`MODEL=.../collab_icra_sim_${VARIANT}.robmot`, with `VARIANT` defaulting to `near_left`.
`newest_gen()` now looks in `collab_icra_sim_${VARIANT}/`. I also made the script executable.

## 6. Running the demo

In every new terminal:
```bash
source ~/ws/setup-grc.bash && export MOTION_SPEC_GEN=~/ws/generation
```
Then use four terminals, in this order:
```bash
~/ws/run-collab-icra.sh sim       # 1. sim; the first run generates and compiles the controller (a few minutes)
~/ws/run-collab-icra.sh bdd       # 2. BDD process: ros2 launch bdd_collab_bhv_cpp launch_collab_icra_sim.yaml
~/ws/run-collab-icra.sh viz       # 3. optional web visualizer
~/ws/run-collab-icra.sh trigger   # 4. ~30 s after step 2: ros2 topic pub /bdd/start std_msgs/msg/Empty "{}" -1
```
- `VARIANT=far_right ~/ws/run-collab-icra.sh sim` runs another place spot.
- `run-collab-icra.sh rerun` reruns the newest built generation without rebuilding.

**Verified output of the first passing run:**
- **FSM:** `... S_PLACE_DOWN → E_REACHED_PLACEMENT_POSE → S_OPEN → E_OBJ_RELEASED → S_DONE → E_RUN_ENDED`.
- **BDD events:** `scenario-start`, `E_PICK_START`, `E_PICK_END`, `E_INTERACTION_DETECTED`,
  `E_PLACE_START`, `E_PLACE_END`, then `Result received ...: TRUE`.

## 7. Rules for keeping it working

- **Do not run `$GRC sync` or `script-setup --ff`.** They move every repo back to upstream branch
  tips and break the setup again. The long-term fix is for the grc_meta maintainer (Vamsi) to pin
  commits, or to update the models for the new motion-spec.
- `MOTION_SPEC_GEN` is not in `~/.bashrc`; export it in each terminal, as in step 6.
- Back up `~/old_ws` or push its `motion-spec` branch somewhere. It is the only copy of
  `b49a3af`'s history.
- When running something alongside another live ROS session, use a separate `ROS_DOMAIN_ID`.

## 8. Known leftovers (not fixed)

- After a run, `motion-spec run` can exit 1 with "provenance consolidation failed:
  runtime/runtime.ttl missing" and a REC SHACL failure. The run data itself is complete.
- `aruco_perception` test `test_collab_model_frames_resolve_in_the_configured_reference_frame` and
  `bdd_exec_ros2`'s `test_provider_omits_stale_transform` fail on the pinned commits. Both failures
  predate my changes.
- `bdd_exec_ros2`'s web visualizer test needs `aiohttp`, which is not installed.
