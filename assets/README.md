# Assets

| File | What | Source | License |
|---|---|---|---|
| `flag_goal_base.stl` | The same flag on a 0.2 m weighted disc, pole 5 cm off-centre, so it stands on its own (current) | as below | CC0 1.0 |
| `flag_goal.stl` | The goal flag: a flagpole with a flag, scaled to 0.8 m and decimated to 3,000 triangles | "Flag pole with generic flag" by Innerscene, https://www.innerscene.com/tools/library/3d-parts/flag-pole-with-generic-flag-030eb8a0 | CC0 1.0 (public domain) |

The scene loads it from this repo's raw GitHub URL, so nothing needs installing. To rebuild it from
the original GLB: load with trimesh, rotate Y-up to Z-up, scale to 0.8 m tall, move the pole's
foot to the origin, `simplify_quadric_decimation(face_count=3000)`, export STL.

## Mars textures

`mars_sand.jpg` (floor) and `mars_rock.jpg` (walls) are ambientCG's
[Ground054](https://ambientcg.com/view?id=Ground054) and [Rock030](https://ambientcg.com/view?id=Rock030)
colour maps, CC0 1.0, shrunk to 512 px and tinted rust orange.
