Clips for the final video. Each file's name starts with the time in the video where it goes
(minutes.seconds), from the script in the Google Doc "SO-101 Simulator: video script and
presentation". Made on Dec 6, 2026. This folder is tracked by git so the whole team can get it.

THE CUT

  python submission-videos/make_video.py

joins everything into videos/final_video.mp4 (1920 x 1080, 1:35) with the script as captions.
Whatever is missing gets a stand-in with a red STAND-IN tag, and the command lists what is missing.
Put your own files here, under these names, and run it again:

  footage/0.00-0.12.mov        the real arm moved by hand with the screen in shot (.mp4 works too)
  footage/0.12-0.27_1.jpg ...  build photos, any number, shown in name order
  footage/1.25-1.35.jpg        a level side photo of the real arm at rest (optional)
  voice/0.00.m4a  voice/0.12.m4a  voice/0.27.m4a  voice/0.39.m4a
  voice/0.52.m4a  voice/1.00.m4a  voice/1.10.m4a  voice/1.25.m4a
                               each line, named by when it starts (.mp3, .wav, .mov and .mp4 work too)

Add --no-captions once the voices are in, if you want the words off the picture.

READY (made from the simulator; on-screen only, the real arm was not moved)

  0:00-0:12  0.00-0.12_title_overlay.png                      transparent title to lay over your opening shot
  0:12-0:27  0.12-0.27_a_assembled_arm_photo.jpg              the milestone photo of the arm, a stand-in for build photos
             0.12-0.27_b_arm_fades_in.mp4               5 s   the rendered arm fading in, for after the build photos
  0:27-0:39  0.27-0.39_diagram.mp4 / .png              12 s   servos > reader > socket > kinematics > renderer
  0:39-0:52  0.39-0.52_a_diagram_reader_and_socket.mp4 / .png  5 s   same diagram, reader and socket highlighted
             0.39-0.52_b_closeup_materials_and_shadows.mp4    16 s   low close-up while the demo plays; use any 8 s
  0:52-1:00  0.52-1.00_replay_in_menu.mp4              13 s   the demo recording playing, whole window with the menu
  1:00-1:10  1.00-1.10_gripper_ball_then_table.mp4     10 s   ball dragged, arm follows, ends at "The table is in the way"
  1:10-1:25  1.10-1.25_a_frame_time_plot.mp4 / .png     6 s   every frame of a 46 s replay: median 9.2 ms, 109 fps
             1.10-1.25_b_numbers_card.mp4 / .png        6 s   1.1 ms servo read, 109 fps, 5 ms reading to frame, under 1 nm
  1:25-1:35  1.25-1.35_a_render_at_rest_side.jpg / _home.jpg   the render at rest, to sit beside your photo
             1.25-1.35_b_names_card.mp4 / .png          5 s   closing card with the four names

  Any time:  spare_full_demo_view_only.mp4             46 s   the whole demo from one camera, no menu

The simulator clips are 2560 x 1600 (whole window) or 1960 x 1600 (3D view only), 60 frames a second,
no sound. The cards are 1920 x 1080.

STILL NEEDED

  From Edward (camera):
    0:00-0:12  The real arm moved by hand with the simulator's screen in the same shot, 20-30 s, steady.
    0:12-0:27  Build photos: printed parts, servos and board, the assembled arm.
    1:10-1:25  Nothing new: reuse a few seconds of the 0:00 shot (arm and screen moving together, no visible delay).
    1:25-1:35  A level side photo of the real arm at rest, to sit beside the render.

  From each speaker (voice or camera), lines as in the Google Doc:
    Rachael  0:00-0:12 and 0:52-1:00        Edward  0:12-0:27 and 1:00-1:10
    Kevin    0:27-0:39 and 1:10-1:25        Jacob   0:39-0:52 and 1:25-1:35

  The arm-to-screen delay was not measured. No delay is visible by eye, and the script now says so.
