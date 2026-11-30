# traffic-simple

A traffic simulator in Rust: city and freeway traffic that looks realistic at 60 fps, built as simply and fast as possible. Lane changes, merges, signalised and priority intersections, and routing to destinations, with a debug view showing what each algorithm decided.

It is a personal project, under active development.

## Running

```sh
cargo run -p ui              # the viewer, with scenarios to choose from
cargo run -p ui -- grid      # start on a scenario, named by its file in scenarios/
cargo test --workspace
```

Scenarios are TypeScript scripts in `scenarios/` that build a network and its traffic; the viewer reloads them on reset.

## Layout

| Crate            | What it is                                                                 |
| ---------------- | -------------------------------------------------------------------------- |
| `sim`            | The core simulation: lanes, vehicles, the models and the update pipeline   |
| `network`        | Road networks described at road level, compiled for the simulation and UI  |
| `demand`         | Flows of vehicles into a simulation, stepped beside it                     |
| `ui`             | egui viewer with a pretty view and a debug view                            |
| `legacy/network` | The old network crate, kept for reference while `network` is rebuilt       |

## Design

[`docs/DESIGN.md`](docs/DESIGN.md) describes the architecture, and each model has its own doc under [`docs/models/`](docs/models/). The models are IDM+ for car following, LMRS for lane changes and Dijkstra for routing.

## License

GPL-3.0-or-later.
