# The true Catch-plane crossing of one human Throw flight (I-LEARN-3, learned human Catch).
# Published on /human_throw_truth ONCE per (track_id, flight_seq) that /human_throws served, when
# the Tracker's raw samples of that flight end: the first descending sample under the plane + 45 mm,
# the track lost or gone, or its next flight. Extrapolated from the last 0.15 s of raw (matched,
# unfiltered) samples with gravity fixed (tracking/crossing_truth.py). Caught or not.

std_msgs/Header header                   # stamp = mocap time of the frame that ended the flight's samples
uint32 track_id                          # as on HumanThrowEvent
uint32 flight_seq                        # as on HumanThrowEvent
geometry_msgs/Point crossing             # mm, mocap WORLD frame; z = the plane; x, y NaN when not usable
builtin_interfaces/Time crossing_time    # ROS time of the crossing; zero when not usable
float32 extrap_s                         # crossing time minus the last kept sample's time; NaN when not usable
uint16 n_window                          # samples in the fitted window
uint16 n_samples                         # raw samples kept for this flight
string reason                            # '' usable; SAMPLES / NO_CROSSING / EXTRAP / NO_SAMPLES (EXTRAP still carries x, y)
