# Unofficial docs

Knowledge bases for Voxburrow, an Android app that turns documentation into spoken lessons. They are baked from public
documentation with [kbbaker](https://github.com/voxburrow/kbbaker).

**Unofficial:** the projects named here did not make, review or endorse these files.

| Knowledge base | Source | Licence |
|---|---|---|
| [PX4](robotics/autopilots/px4) | [PX4 Guide](https://docs.px4.io) | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |

## Layout

`index.json` lists all packs for the app; `bake.py --index .` writes it.

    category/topic/name/
      recipe.toml   which pages, in what order, from which commit
      words.txt     pronunciations (optional)
      chains.md     lessons, as steps with their sources (optional)
      scripts/      the text of each lesson, as it is spoken (optional)
      pack.json     the result; do not edit by hand

Each knowledge base keeps the licence of the documentation it comes from. The credit, source commit and list of changes
are inside its `pack.json`.
