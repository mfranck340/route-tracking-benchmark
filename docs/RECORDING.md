# Recording the vehicle in CARLA

The main README GIF is an actual CARLA `sensor.camera.rgb` recording of the project's LQR controller driving a Tesla Model 3 on Town03, route 16. It is not a desktop recording or a trajectory plot.

The capture uses a rear chase camera, 960 × 540 source frames at 20 frames/s, ClearNoon weather with fog disabled, and the unchanged LQR tuning. Reference-debug arrows are hidden only for the recording. The vehicle model is colored blue for visibility. Original benchmark datasets are unchanged.

## Start a rendered Town03 world

Use a dedicated CARLA 0.9.16 session with rendering enabled. The recorder connects to the already loaded map and does not reload it.

On the validated machine, switching from Town10HD to Town03 at runtime caused a renderer crash. Selecting Town03 as the initial map worked. In the existing `[/Script/EngineSettings.GameMapsSettings]` section of `CARLA/CarlaUE4/Config/DefaultEngine.ini`, the temporary startup values were:

```ini
GameDefaultMap=/Game/Carla/Maps/Town03.Town03
ServerDefaultMap=/Game/Carla/Maps/Town03.Town03
```

Keep a copy of the original file and restore it after starting the dedicated recording session. The original configuration was restored after this release's recording.

Start CARLA with a compatible GPU:

```bash
./CARLA/CarlaUE4.sh -RenderOffScreen -nosound -quality-level=Epic -ResX=960 -ResY=540
```

`-nullrhi` cannot produce an RGB camera recording.

## Capture frames

From the repository root, using the Docker image:

```bash
mkdir -p logs
docker run --rm --network host --user "$(id -u):$(id -g)" \
  -v "$PWD:/workspace" control-ddmpc \
  python3 scripts/record_carla_demo.py --steps 500 --output-dir logs/carla-camera
```

Use a fresh output directory for each capture. The recorder writes lossless PNG frames, run CSV/JSON files, and `capture.json` with frame IDs and timestamps. It checks frame continuity and vehicle movement, then removes its actors and restores world settings/weather. The recorded release demonstration completed 500 controller steps and received 501 contiguous RGB frames.

## Encode the README GIF

Install FFmpeg and, optionally, Gifsicle on the encoding machine. The published excerpt covers seconds 12–20 of the captured camera sequence, at 1× simulation speed, encoded as an eight-second 720 × 405 GIF at 10 frames/s:

```bash
ffmpeg -y -framerate 20 -pattern_type glob -i 'logs/carla-camera/frames/*.png' \
  -filter_complex '[0:v]trim=start=12:duration=8,setpts=PTS-STARTPTS,fps=10,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle' \
  -loop 0 logs/carla-camera/unoptimized.gif

gifsicle -O3 --lossy=60 --colors 128 logs/carla-camera/unoptimized.gif \
  -o assets/carla-driving.gif
```

The released GIF was encoded using a slightly longer palette-training interval and then trimmed to this excerpt. Quantization/optimization reduces file size; it does not interpolate vehicle motion or synthesize frames. `assets/carla-driving.json` records its provenance. Raw frames and run logs remain outside the public release.
