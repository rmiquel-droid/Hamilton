# Hamilton

An autopilot for Kerbal Space Program 2 Redux, in the spirit of [MechJeb 2](https://github.com/MuMech/MechJeb2). Named after Margaret Hamilton, who led the team that wrote the Apollo flight software.

Point it at a target and it can fly from the launch pad to orbit around the Mun or Duna, or bring you back home.

**Download:** [latest release](https://github.com/rmiquel-droid/Hamilton/releases/latest) or [SpaceDock](https://spacedock.info/mod/5077/Hamilton)

## What it does

Open it from the app bar in flight. The window has three tabs.

- **Go** (the ship flies itself)
  - **Launch** to orbit, or straight on to a moon, ship or planet you have targeted
  - **Land**, on a spot picked on the map or wherever you are
  - **Transfer** to a moon, a ship or a planet, and back from a moon to its planet
  - **Rendezvous** with a ship, and dock with it
- **Plan** (creates and edits maneuver nodes; nothing flies until you press Execute): circularize, change apoapsis or periapsis, inclination, Hohmann transfer, match planes or velocity, course correction, planet transfer
- **Info**: orbit readout, which can be popped out

While an autopilot runs, the window shrinks to its progress. **Abort** stops any autopilot.

Switches at the bottom of the window:

- **Auto-warp**: time-warps to the next burn or event.
- **Auto-stage**: drops a stage that has run dry, during ascent and node burns.
- **Deploy in orbit** (off by default): drops the fairings and opens solar panels and antennas once an autopilot finds the ship in orbit. Engine shrouds stay on. It does not happen during a landing, and it cannot be undone.

## Install

1. You need KSP2 Redux (which includes SpaceWarp2).
2. Unzip `Hamilton.zip` into a folder `Mods/Hamilton/` in your game, so that `Hamilton.dll` and `swinfo.json` sit directly inside it.
3. Turn the mod on for your campaign in the Mods menu.

To remove it, delete the `Mods/Hamilton/` folder. Hamilton adds no parts.

## Quick start

- **Reach orbit:** on the pad, open **Go > Launch**, set the altitude and press **Launch**.
- **Go to the Mun:** select the Mun as target, then **Go > Launch > Launch to Mun** from the pad, or **Go > Transfer** from orbit.
- **Come back:** from orbit around a moon, open **Go** and choose **Return to** its planet. No target is needed.
- **Land:** in orbit, open **Go > Land**, pick a spot on the map (or leave the fields empty) and press **Land**.

## Good to know (0.1.0 is an early release)

- **Back up your save first.** This is a young mod.
- **Power:** a planet transfer can wait months for its window. Make sure your ship can keep its battery charged, or it will not be able to turn. Panels inside a fairing give no power: tick **Deploy in orbit**.
- **Entering an atmosphere:** close panels and antennas first, or they may break off. Hamilton does not close them.
- **Launch to target** and **Transfer** stop about 150 m from a ship. Tick **Dock on arrival** to have them dock as well.
- **Docking** needs a free port of the same size on both ships, RCS thrusters and monopropellant, and a range under 500 m. It switches RCS on and off itself. Command pods carry very little monopropellant: add a tank if your ship has to move far.
- **Transfer** to a ship refuses if both orbits are within 15 km of the same height. Raise or lower your orbit first.
- **Landing with an atmosphere** needs parachutes, and the mod does not stage for you. Separate what should not land while it coasts. Landing on a chosen spot also needs the impact prediction turned on (Settings > Precise Reentry). This is the least tested part.
- Leaving an airless moon, the orbit can end up a few degrees off the inclination you asked for.
- Launching from a moon straight back to its planet is untested.

## Reporting problems

Open a [GitHub issue](https://github.com/rmiquel-droid/Hamilton/issues) with what you pressed, what happened, and the game log if you can (`%USERPROFILE%\AppData\LocalLow\Intercept Games\Kerbal Space Program 2\Player.log` on Windows).

## Building from source

This repository holds only the mod. Create a Redux mod project with the Redux SDK Manager, copy `MJReduxProject/Assets/Hamilton` into its `Assets` folder, and use **Deploy To Zip File** on the `Hamilton` mod asset.

## License and credits

Hamilton is licensed under the [GPL-3.0](LICENSE).

- **MechJeb 2**: the inspiration for what this mod does and how several things work. No MechJeb code is included.
- **K2-D2** by cfloutier and its Redux port: the fuel check for staging and the reading of the impact prediction are adapted from it ([CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/), modified), and it showed how to reach several parts of the game.
- **Flight Plan Redux**: showed how to create maneuver nodes.

Parts of this mod were written with AI assistance.
