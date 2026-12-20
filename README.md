# kRPC-Python-Collection

You can find the official documentation for the Addon at [https://krpc.github.io/krpc/index.html](https://krpc.github.io/krpc/index.html).

This repository features straightforward Python scripts designed for launching and managing a rocket within the [Kerbal Space Program (KSP)](https://store.steampowered.com/app/220200/Kerbal_Space_Program/) space simulator. These are hobby scripts designed for a computer game, not a professional program requiring flawless documentation. Use them only if you're already familiar with KSP.

Note: The scripts completely ignore the existence of SolidFuel Boosters but that's intentionally in order to account for different rocket types. Just tab the space key once your SRBs are empty or modify the script yourself.
The launch script solely checks for the existence of active thrust, without considering the source of that thrust. If there is no thrust being generated, the script will automatically initiate staging regardless.

## *Usage:*

**1. Download the KSP-Addon from Github ([https://github.com/krpc/krpc/releases/download/v0.6.0/krpc-0.6.0.zip](https://github.com/krpc/krpc/releases/download/v0.6.0/krpc-0.6.0.zip)) and copy it to the KSP Game Folder:**

```bash
wget https://github.com/krpc/krpc/releases/download/v0.6.0/krpc-0.6.0.zip
```

Unzip it and copy the content from the "`GameData`" folder, which should be the "`ModuleManager.4.2.3.dll`" file and the "`kRPC`" directory, to the KSP Game Folder. If you installed KSP over Steam on Linux, the game folder is at:
`~/.steam/steam/steamapps/common/Kerbal Space Program/GameData/`, which can also be accessed via "`~/.local/share/Steam/steamapps/common/Kerbal Space Program/GameData`".

Start KSP and verify that the new Addon was installed correctly and works as intended. Then...

**2. Get the scripts by cloning this repository to your pc (or download the scripts however you want):**
```bash
git clone https://github.com/Tornado3P9/kRPC-Python-Collection.git
```

**3. Ensure Python is installed on your system, then use `pip` to install the required Python libraries for the scripts:**

```bash
sudo apt install python3 python3-pip
python3 -m venv ./.venv
source ./.venv/bin/activate
pip install -r requirements.txt
```

**or use `uv` instead of pip (https://docs.astral.sh/uv/getting-started/installation/):**

```bash
uv venv
uv sync
```

**4. When KSP is running, the Addon is activated, and a rocket is positioned on the launch pad, initiate the launch script using `pip`:**

```bash
deactivate &> /dev/null; source ./.venv/bin/activate
python src/launch.py --help
python src/launch.py
```

**or using `uv`**

```bash
uv run src/launch.py --help
uv run src/launch.py
```

**Instead of using just the default settings you might want to customize some parameters:**

```bash
uv run src/launch.py --target 95000 --compass 225 --ag5 True
```

```bash
uv run src/maneuver_node.py --circularize_at pe
```

## Really cool stuff:

- [Building an Autopilot to Reach Orbit in KSP (Automatic Gravity Turns with kOS) – Orbital Green Friend](https://youtu.be/eGU9EKibPVI)
- [Rebuilding Maneuver Nodes From Scratch in KSP (with kOS) – Orbital Green Friend](https://youtu.be/Wkhiwxw49oI)
- [Can you do Orbit Determination in Kerbal Space Program? – Jamie Logan Aerospace](https://youtu.be/tRvQYuK3agk)
- [KSP - Let's Do The Math – Playlist – Mike Aben](https://www.youtube.com/playlist?list=PLB3Ia8aQsDKgAa9pyjeSDic49oi591zqC)
- [Astro 310 Lessons – Playlist – USAFA Astronautics & Space Ops](https://www.youtube.com/playlist?list=PLhKnLRfabC1ZHGLdA4TBBmsyP6LVRX9w2)
- [Geostationary, Molniya, Tundra, Polar & Sun Synchronous Orbits Explained – Scott Manley](https://youtu.be/PZAkiXNJIqc)
- [Why Spacecraft Are Using These Crazy Routes To The Moon - Weak Stability and Ballistic Capture. – Scott Manley](https://youtu.be/WVrWcbyOmxY)
- [Christopher Scott Vaughen](https://www.youtube.com/@csvaughen/videos)
