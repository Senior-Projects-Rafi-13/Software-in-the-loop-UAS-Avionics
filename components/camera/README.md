# Camera: Raspberry Pi Camera Module 3 Wide

`camera_model.py` holds the field-of-view model. The camera points straight down, so its ground footprint at altitude h is 2·h·tan(VFOV/2) along the nose by 2·h·tan(HFOV/2) across, rotated with the drone's heading. With 102° × 67°, that is 3.7 m × 2.0 m at 1.5 m.

Each frame reports whether the marker is inside that footprint and, if it is, its offset from the drone. Image resolution and whether the marker would actually be detectable are not modelled.
