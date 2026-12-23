English · [한국어](README_KO.md)

# srf-twin — the real robot and its world, copied into the simulator

> **Status**: structure only, no code yet. What goes in and in which order: [docs/plan.md](docs/plan.md) (Korean).

| Folder | What it will hold |
|---|---|
| `world` | the sensed world (3D map) becomes the simulator's world |
| `calibration` | make the simulator match the real robot: masses, friction, motors, camera mount |
| `mirror` | a simulated robot that follows the real one live, and the difference between them |

## License

MIT — see [LICENSE](LICENSE).
