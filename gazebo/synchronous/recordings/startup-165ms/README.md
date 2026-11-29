# Gravity compensation before the first control reply

At the common cold start the asynchronous QNX worker's first nonzero effort arrived at 165 ms. Both five-second fixed-schedule cases use this waiting time, the same published SS-Epi solver after handoff and the same Gazebo/DART world. Conventional local gravity compensation during the wait reduced whole-course tool error from 45.582 to 26.398 mm. The number of physical milliseconds above 2 rad/s fell from 359 to zero. The [frozen design](design.json) records the hypothesis and scores. The [full comparison](comparison.json) reports both whole-course and startup results, with the adjacent-tick alignments used to check the free-fall model.

From the synchronous directory, run this command using standard Python to check the original observed efforts and states.

```sh
python audit_startup.py recordings/startup-165ms ../recordings/qnx-guard-5s author-model.json startup-grade.json
```

To repeat both live courses, follow the [Gazebo build instructions](../../README.md) for the signed plant observer plugin and the authors' ROS workspace. Run the following in the sourced environment used by the other fixed-schedule courses.

```sh
python startup_case.py zero author-model.json build/startup-zero --plugins /tmp/hold-position-sync-plugins
python startup_case.py gravity author-model.json build/startup-gravity --plugins /tmp/hold-position-sync-plugins
```

These are field-simulator diagnostics. The experiment changed local actuation during a measured wait while keeping the post-handoff solver fixed. The native asynchronous guard traces come from the separate original run.
