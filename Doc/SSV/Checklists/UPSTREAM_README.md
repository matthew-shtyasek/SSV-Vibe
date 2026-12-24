# SSV CHECKLISTS 1.2 (for SSV 1.17)

NASSP-style interactive checklists for Orbiter Space Shuttle Vessel Addon

Ports over the NASSP implementation of an interactive checklist in the ExtMFD module.
Has automatic check off of switches, and allows automatic execution of checklist.
FLSH shows the switch for the current step in the virtual cockpit with a blinking yellow box.


BEFORE INSTALLING, make a copy of your original
  <Orbiter>\Modules\SSV_OV.dll
so you can uninstall. When SSV is updated, do NOT install this
add-on over the new version: wait for a matching SSV Checklists
release.


INSTALL

This release only works with SSV 1.17. For SSV 1.16 use SSV Checklists 1.0.

1. Install Orbiter 2024 and SSV 1.17 as usual, and check SSV works.
2. Back up <Orbiter>\Modules\SSV_OV.dll (see above).
3. Copy over the Doc, Modules and Textures folders to your Orbiter + SSV root folder, and yes to replace files.
4. In the Launchpad, Modules tab, tick ExtMFD so you can access.


UNINSTALL

Put your original SSV_OV.dll back in <Orbiter>\Modules\, then delete:
  Doc\Space Shuttle Vessel\Checklists\
  Textures\SSV\ChecklistMFD\
  SSV Checklists ReadMe.txt


USING THE CHECKLIST MFD

Open an MFD (Ctrl+F4 > External MFD, or a panel MFD) and select the
mode "Checklist"

Main page buttons:
  NAV   list of checklists (highlight one, SEL to start it)
  UNDO  step back
  INFO  details of the step, including the switch it watches, the
        target position and the switch's current position
  AUTO  auto complete: steps tick off when the switch reaches the
        target (on by default; must be on for EXEC to work)
  EXEC  auto execute: the checklist moves the switches itself
  PRO   step done (for steps with no switch)
  FAIL  step failed (starts its fail checklist, if it has one)
  FLSH  flashing: a blinking yellow box marks the switch for the
        current step in the virtual cockpit
  UP/DN/PgUP/PgDN scroll; BCK returns to the current step


Checklists open by themselves when the associated MET time triggers. Press BCK to see the active
one.


INCLUDED CHECKLISTS

Checklists are incomplete. This is the most work to complete, but the framework port should allow updates to the checklist xls files without having to rebuild the dll. Feel free to update these yourselves, but please do make pull requests if you feel your checklists are more up to date than current build.

Doc\Space Shuttle Vessel\Checklists\
  STS-1.xls  STS-3.xls  STS-8.xls  STS-26R.xls
  STS-76.xls STS-107.xls STS-126.xls
                       Ascent checklists for the historic missions,
                       based on the SSU v5 Condensed Ascent checklist
  SSV Default Checklist.xls
                       baseline test checklist (just checks HUD power)



SSV Checklist Item Reference.xlsx
                       Just a reference doc showing every switch the checklists can use, with its
                       positions, and what every checklist column does


CURRENT LIMITATIONS

- Lights, talkbacks, pushbuttons, the DAP and the keyboard cannot be
  checked: those steps need PRO.
- EXEC cannot set circuit breakers or thumbwheels (they still tick
  off when you set them) or hold spring-loaded switches.
- No highlight on the switch to move yet (use INFO).
- During a countdown hold, T-minus keeps counting until the count
  resumes.



CREDITS AND LICENCE

Biggest credit goes to the NASSP team as this is a direct port.
Checklist controller, xls reader and MFD all ported from Project
Apollo - NASSP (https://github.com/orbiternassp/NASSP).

Ascent checklist content based on the SSU v5 Condensed Ascent
checklist. (https://www.dropbox.com/scl/fi/vqebdfwbtvotc1f761oes/SSU-CONDENSED-ASCENT.pdf?rlkey=10yq2zepd6wadbxoqr42d8tuu&e=2)

Space Shuttle Vessel by the GLS-SSV team
(https://github.com/GLS-SSV/SSV).

SSV and NASSP are licensed under the GNU General Public License,
version 2 or later, and so is this add-on. The source code of the
changes is in Doc\Space Shuttle Vessel\Checklists\Source\.
The licence text is in your SSV installation.

Author: airqualityanthony


CHANGES

1.2  FLSH: a blinking yellow box marks the current step's switch in the VC
1.1  Updated for SSV 1.17; item reference adds panels A11-A15
1.0  First release, for SSV 1.16
