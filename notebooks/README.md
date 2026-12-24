# Notebooks

Jupyter notebooks (`.ipynb`) for analysing the project's data. They run on your computer and on Google Colab, with the same `requirements.txt`. They do not need ROS or the simulation; they read saved files such as the SLAM maps in `maps/`.

| File | Purpose |
|---|---|
| `getting_started.ipynb` | Checks the setup, then loads and plots a SLAM map. Copy it to start a new notebook |
| `03_map_enhancement_ml.ipynb` | Filters a SLAM map with a random forest, rebuilds floors, ceilings and walls, and scores the result against the simulated laboratory. Saves to `maps/<map>/enhanced/` |
| `requirements.txt` | The Python packages, for both places. Add a line when a notebook needs another package |
| `COLCON_IGNORE` | Keeps `colcon build` out of this folder |

## On your computer

Once, in a new terminal in the `uav_visual_slam` folder (about 1.1 GB):

```bash
sudo apt install python3-venv
python3 -m venv ~/uav_notebooks_venv
env -u PYTHONPATH ~/uav_notebooks_venv/bin/pip install -r notebooks/requirements.txt
```

Each time, from the same folder:

```bash
env -u PYTHONPATH ~/uav_notebooks_venv/bin/jupyter lab notebooks/getting_started.ipynb
```

The packages go into their own environment, so ROS and the system Python stay as they are. `env -u PYTHONPATH` keeps ROS packages out of the notebooks. Never use `sudo pip` or `--break-system-packages`. Do not activate this environment in a terminal where you run `colcon build`.

After you change `requirements.txt`, run the `pip install` line again.

## On Google Colab

1. In [Google Drive](https://drive.google.com), create a folder `uav_visual_slam` in My Drive.
2. Upload this `notebooks` folder into it. To use a map, also create a folder `maps` there and upload one map folder into it. `points.pcd` and `trajectory.tum` are enough; `map.osa` is large and not needed.
3. In Drive, double-click `getting_started.ipynb`. If it does not open in Colab, right-click it and choose Open with > Google Colaboratory.
4. Run the cells from the top and allow access to Drive when asked. The first cell installs the missing packages; Colab forgets them when the runtime ends, so run it each time.

If Colab asks to restart the session after the install, restart and run the cells again. If you put the project elsewhere in Drive, change `DRIVE_PROJECT` in the first cell.

The copy in Drive and the one on your computer are separate. Changes in one do not appear in the other; download or upload the notebook to carry them over.

## Colab page, your computer

Colab can also show the notebook while the code runs on your computer. Start the server like this:

```bash
env -u PYTHONPATH ~/uav_notebooks_venv/bin/jupyter lab --no-browser --port=8888 --ServerApp.port_retries=0 \
  --ServerApp.allow_origin='https://colab.research.google.com' --ServerApp.allow_credentials=True
```

Then, in Colab, open the menu beside Connect, choose "Connect to a local runtime" and paste the `http://localhost:8888/...` address that the terminal printed. Start the server in the `uav_visual_slam` folder. Only do this with notebooks you trust, because they can then read and change files on your computer. See [Google's instructions](https://research.google.com/colaboratory/local-runtimes.html).
