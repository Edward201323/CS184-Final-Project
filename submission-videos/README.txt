Clips for the final video (1:27). Each file's name starts with the time in the video where it goes
(minutes.seconds), from the script in the Google Doc "SO-101 Simulator: video script and
presentation". Made on Dec 6, 2026. This folder is tracked by git so the whole team can get it.

THE CUT

  python submission-videos/make_video.py

joins everything into videos/final_video.mp4 (1920 x 1080, 1:27) with the script as captions.
Whatever is missing gets a stand-in with a red STAND-IN tag, and the command lists what is missing.
Put your own files here, under these names, and run it again:

  footage/0.00-0.27.mov        27 seconds, the real arm and the simulator side by side (.mp4 works too):
                                 0:00-0:12  the arm moved by hand in Live arm, the screen following
                                 0:12-0:27  the simulator playing "showcase" on the real arm
  footage/1.17-1.27.jpg        a level side photo of the real arm at rest (optional)
  voice/0.00.m4a  voice/0.12.m4a  voice/0.27.m4a  voice/0.39.m4a
  voice/0.52.m4a  voice/1.02.m4a  voice/1.17.m4a
                               each line, named by when it starts (.mp3, .wav, .mov and .mp4 work too)

Add --no-captions once the voices are in, if you want the words off the picture.

WHO SAYS WHAT

  0:00-0:12  Rachael      0:12-0:27  Edward      0:27-0:39  Kevin      0:39-0:52  Jacob
  0:52-1:02  Edward       1:02-1:17  Kevin       1:17-1:27  Jacob

READY (made from the simulator; on-screen only, the real arm was not moved)

  0:00-0:27  0.00-0.27_title_overlay.png                      transparent title, laid over the first seconds
  0:12-0:27  0.12-0.27_stand_in_showcase_on_screen.mp4  13 s  "showcase" on screen: a stand-in until the side-by-side exists
  0:27-0:39  0.27-0.39_diagram.png                             servos > reader > socket > kinematics > renderer
  0:39-0:52  0.39-0.52_a_diagram_reader_and_socket.png         same diagram, reader and socket highlighted
             0.39-0.52_b_closeup_materials_and_shadows.mp4    16 s   low close-up while the demo plays; 8 s are used
  0:52-1:02  0.52-1.02_gripper_ball_then_table.mp4      10 s  ball dragged, arm follows, ends at "The table is in the way"
  1:02-1:17  1.02-1.17_a_frame_time_plot.png                   every frame of a 46 s replay: median 9.2 ms, 109 fps
             1.02-1.17_b_numbers_card.png                      1.1 ms servo read, 109 fps, 5 ms reading to frame, under 1 nm
  1:17-1:27  1.17-1.27_a_render_at_rest_side.jpg / _home.jpg   the render at rest
             1.17-1.27_b_names_card.png                        closing card with the four names

  Not in the cut:
             spare_full_demo_view_only.mp4              46 s  the whole demo from one camera; stands in for 0:00-0:12
             fallback_replay_in_menu.mp4                13 s  a recording replaying on screen, in case the motors cannot play "showcase"

The simulator clips are 2560 x 1600 (whole window) or 1960 x 1600 (3D view only), 60 frames a second,
no sound. The cards are 1920 x 1080 pictures; the cut holds each on screen for as long as it needs.

The arm-to-screen delay was not measured. No delay is visible by eye, and the script says so.
