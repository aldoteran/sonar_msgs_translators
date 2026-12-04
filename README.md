# sonar_msgs_translators
This is a simple package with a bunch of translator nodes that take sonar
messages in their native format, e.g. right now we're only testing the
Norbit WBMS bathymetry and watercolumn messages,
and maps them to the community-standard `marine_acoustic_msgs`.

# TODO:
- [ ] launchfiles
- [ ] remove hardcoded topics

# Running tests
ChatGPT hooked us up with some unit tests that can be run automatically
by running:
```
colcon test --packages-select sonar_msgs_translators
```
It'll finish cleanly if there were nothing failed. If you want to see the whole
output:
```
colcon test --packages-select sonar_msgs_translators --event-handlers console_direct+
```
If the 'uncrustify' test is failing, it means that the formatting in the code is
not up to ROS2 standard. Not my favorite styling but it is what it is; you can
reformat it automatically by running:
```
ament_uncrustify --reformat
```
in the root of the package. Works well.
