# Hamilton

An autopilot for Kerbal Space Program 2 Redux, in the spirit of [MechJeb 2](https://github.com/MuMech/MechJeb2). Named after Margaret Hamilton, who led the team that wrote the Apollo flight software.

## What it does

Open it from the app bar in flight. The window has three tabs.

- **Go** (the ship flies itself)
  - Launch to orbit, or launch to a moon or ship you have targeted
  - Land, on a spot picked on the map or wherever you are
  - Transfer to a moon, a ship or a planet, and back from a moon
  - Rendezvous with a ship, and dock with it
- **Plan** (only creates and edits maneuver nodes): circularize, change apoapsis or periapsis, inclination, Hohmann transfer, match planes or velocity, course correction, planet transfer
- **Info**: orbit readout, which can be popped out

Auto-warp and auto-stage are switches at the bottom of the window. **Abort** stops any autopilot.

## Install

1. You need KSP2 Redux (which includes SpaceWarp2).
2. Unzip `Hamilton.zip` into a folder `Mods/Hamilton/` in your game, so that `Hamilton.dll` and `swinfo.json` sit directly inside it.
3. Turn the mod on for your campaign in the Mods menu.

## Good to know (0.1.0 is an early release)

- **Back up your save first.** This is a young mod.
- **Launch to target** and **Transfer** stop about 150 m from a ship. Tick **Dock on arrival** to have them dock as well.
- **Docking** needs a free port of the same size on both ships, RCS thrusters and monopropellant, and a range under 500 m. It switches RCS on and off itself. Command pods carry very little monopropellant: add a tank if your ship has to move far.
- **Transfer** to a ship refuses if both orbits are within 15 km of the same height. Raise or lower your orbit first.
- **Landing with an atmosphere** needs parachutes, and the mod does not stage for you. Separate what should not land while it coasts. Landing on a chosen spot also needs the impact prediction turned on (Settings > Precise Reentry). This is the least tested part.
- Leaving an airless moon, the orbit can end up a few degrees off the inclination you asked for.

Please report problems in the GitHub issues, with what you pressed, what happened, and the game log if you can.

## License and credits

Hamilton is licensed under the [GPL-3.0](LICENSE).

- **MechJeb 2**: the inspiration for what this mod does and how several things work. No MechJeb code is included.
- **K2-D2** by cfloutier and its Redux port: the fuel check for staging and the reading of the impact prediction are adapted from it ([CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/), modified), and it showed how to reach several parts of the game.
- **Flight Plan Redux**: showed how to create maneuver nodes.

Parts of this mod were written with AI assistance.
