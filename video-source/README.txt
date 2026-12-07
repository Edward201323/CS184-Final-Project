Everything the final video (1:40) is cut from. Files are named by the time in the video where they
go (minutes.seconds), following the script in the Google Doc "SO-101 Simulator: video script and
presentation". Last reorganized Dec 6, 2026. This folder is tracked by git so the whole team has it.

TO MAKE THE VIDEO

  python video-source/make_side_by_side.py   # only if a source clip or its timing changed
  python video-source/make_video.py          # writes submission-videos/final_video.mp4

The video has no words on the picture. Add --captions to the second command to write each line
under its picture.

THE SCRIPT

  0:00-0:10  Rachael  the simulator alone, from in front: the arm unfolds and waves hello, title over it
  0:10-0:25  Edward   the motors playing a recording on the real arm, beside the simulator tracking it
  0:25-0:37  Rachael  the real arm moved by hand, beside the simulator following
  0:37-0:51  Kevin    the diagram
  0:51-1:05  Jacob    the diagram with the reader and socket highlighted (5 s), then the close-up (9 s)
  1:05-1:15  Edward   the gripper ball dragged, the arm stopped by the table
  1:15-1:28  Kevin    the frame-time plot (6 s), then the numbers card (7 s)
  1:28-1:40  Jacob    the render at rest (6 s), then the names card (6 s)

WHAT IS HERE

  make_video.py                 cuts the whole video
  make_side_by_side.py          makes footage/0.10-0.37.mp4 from the clips in footage/sources/

  0.00-0.10_a_wave_intro.mp4                     the simulator playing the "wave" motion, 3D view only, on
                                                 screen only, at 1.5 times its speed; made by
                                                 streamer/make_wave.py. 10 s are used
  0.00-0.10_b_title_overlay.png                  title laid over the first seconds
  footage/
    0.10-0.37.mp4               the real arm beside the simulator: the motors playing the "showcase"
                                recording to 0:25, then the arm moved by hand to 0:37
    sources/
      0.10-0.25_phone_record_demo.mp4        phone clip: the motors playing "showcase" (no sound)
      0.10-0.25_screen_showcase_on_arm.mp4   the simulator's recording of that same take, cut to the arm
      0.25-0.37_phone_physical_demo.mp4      phone clip: the arm moved by hand (no sound)
      0.25-0.37_screen_live_arm.mp4          the simulator's recording of that same take, 3D view only
      originals/                             the four files exactly as they were filmed and recorded on Dec 6;
                                             the two phone .MOV files still have their sound
  0.37-0.51_diagram.png                          servos > reader > socket > kinematics > renderer
  0.51-1.05_a_diagram_reader_and_socket.png      the same diagram, reader and socket highlighted
  0.51-1.05_b_closeup_materials_and_shadows.mp4  low close-up of the renderer; 9 s are used
  1.05-1.15_gripper_ball_then_table.mp4          the ball dragged, the arm following, stopped by the table
  1.15-1.28_a_frame_time_plot.png                every frame of a 46 s replay: median 9.2 ms, 109 fps
  1.15-1.28_b_numbers_card.png                   1.1 ms servo read, 109 fps, 5 ms reading to frame, under 1 nm
  1.28-1.40_a_render_at_rest_home.jpg, _side.jpg the render at rest
  1.28-1.40_b_names_card.png                     closing card with the four names

  voice/                        each speaker's line goes here, named by when it starts:
                                0.00 Rachael   0.10 Edward   0.25 Rachael   0.37 Kevin
                                0.51 Jacob     1.05 Edward   1.15 Kevin     1.28 Jacob
                                (0.00.m4a and so on; .mp3, .wav, .mov and .mp4 work too)

STILL NEEDED

  The eight voice lines, in voice/. Until they are there the video is silent. Each file starts at
  its line's time and is not trimmed or stretched, so a line that runs past its slot overlaps the
  next one. The slots are 10, 15, 12, 14, 14, 10, 13 and 12 seconds.
  Optional: footage/1.28-1.40.jpg, a level side photo of the real arm at rest, shown beside the render.

NOTES

  Both halves of the side-by-side are real recordings of the same take: the phone on the arm, and the
  simulator's own video of its window. In the motor take the simulator shows where the real arm is.
  They are lined up by the START times at the top of make_side_by_side.py: the hand take by its motion,
  to about a tenth of a second, and the motor take by eye, to about two tenths.
  The arm-to-screen delay was not measured. No delay is visible by eye, and the script says so.
