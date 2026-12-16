# AGENTS.md

- Test data: `/home/developer/Downloads/berlin-261212.osm.pbf`. Write scratch apps against it; do not fetch OSM.
- Never download and execute external binaries.
- Run cargo/rustc with `LD_LIBRARY_PATH` unset (`env -u LD_LIBRARY_PATH cargo test`) — the session default breaks linking. Not needed in CI.
– Use release for testing.
