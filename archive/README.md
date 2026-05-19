# Archived Code & Experiments

This folder replaces the old `test/` dumping ground to keep the root directory pristine. It contains historical iterations, test beds, and diagnostic utilities that were necessary at one point but are not part of the active production firmware.

### Folders Map
- **/diagnostics/**: Sensor reading scripts, encoder raw tick verifications, and isolated motor component tests.
- **/old_esp8266/**: The legacy iteration of the codebase built originally for the NodeMCU/ESP8266 architectures.
- **/stable_versions/**: Previous codebases that successfully ran algorithms (like basic oscillation runs) before heavy modifications were applied. Useful if the master branch breaks and we need a point-in-time rollback.