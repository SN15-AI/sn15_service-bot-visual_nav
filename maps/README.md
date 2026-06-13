# Fresh Map Workspace

Existing map artifacts were intentionally cleared before the next navigation test.

Use this prefix for the next generated navigation map:

```bash
scripts/save_oak_vision_map maps/sn15_fresh_nav_map
```

Expected files after mapping:

- `sn15_fresh_nav_map.yaml`
- `sn15_fresh_nav_map.pgm`
- `sn15_fresh_nav_map.posegraph`

Before live navigation, save or confirm the home pose so the matching `.home.json`, `.map_odom_anchor.json`, `.current_pose.json`, and `.traversed_path.jsonl` files are created for this same prefix.
