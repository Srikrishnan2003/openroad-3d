# OpenRoad Engine — 4–6 MB Hybrid Asset Baseline

The pure C++ **OpenRoad Engine** core (`libopenroad.so` / APK) stays lean (`~1.2 MB`) and boots immediately using procedural fallbacks when `assets/` packs are not bundled. Dropping compressed assets into the folders below automatically upgrades visuals & audio **once at startup** (zero per-frame heap allocations, locked 60 FPS):

| Layer | Path | Format & Target Size | Loaded By | Fallback When Absent |
| :--- | :--- | :--- | :--- | :--- |
| Asphalt Albedo | `assets/tex/asphalt_albedo.astc` | ASTC `6×6` `512×512` (~118 KB) | `engine/assets/texture_bank.hpp` | GLSL speckle/micro-grain |
| Asphalt Normal | `assets/tex/asphalt_normal.astc` | ASTC `6×6` `512×512` (~118 KB) | `engine/assets/texture_bank.hpp` | Flat road crown normal |
| Asphalt Roughness | `assets/tex/asphalt_rough.astc` | ASTC `6×6` `512×512` (~118 KB) | `engine/assets/texture_bank.hpp` | Procedural puddle roughness `0.04` |
| Concrete / Curb Wear | `assets/tex/curb_wear.astc` | ASTC `6×6` `512×512` (~118 KB) | `engine/assets/texture_bank.hpp` | Crisp painted red/white curb |
| Building Facade Atlas | `assets/tex/building_atlas.astc` | ASTC `6×6` `512×512` (~118 KB) | `engine/assets/texture_bank.hpp` | Procedural mullion window grid |
| Sculpted Hero & Traffic Meshes | `assets/mesh/{hero_chassis,traffic_hatch,traffic_sedan,traffic_van,traffic_suv,traffic_bus,traffic_truck}.qmsh` | `QMSH` v1 (16-bit delta pos + 8-bit octahedral normals, ~3× smaller) | `engine/assets/qmesh_loader.hpp` | Procedural lofted/recipe meshes |
| Impact & Storm Stems | `assets/audio/{crash_crunch,glass_shatter,exhaust_pop,thunder}.ops1` | Mono Opus `24–32 kbps` | `engine/assets/opus_slot.hpp` + `engine/audio/audio_synth.hpp` | Enhanced C++ synth bursts + tunnel reverb |

## Target Total Package Budget (`4–6 MB`)
- Core engine binary (`libopenroad.so` + resources): **`~1.2 MB`**
- 5× ASTC `6×6` seamless surface maps (`512×512`): **`~0.6 MB`** (expandable to full PBR sets `~1.8 MB`)
- Sculpted `QMSH` car/landmark packs: **`~0.8–1.5 MB`**
- Mono Opus `24–32 kbps` SFX stems: **`~0.3–0.6 MB`**
