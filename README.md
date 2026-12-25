> **Unofficial fork of [GLS-SSV/SSV](https://github.com/GLS-SSV/SSV), development version 1.17-dev (based on SSV v1.16).** This is not an official release of Space Shuttle Vessel and it is not made by the GLS-SSV team.
>
> - **What is added:** the Payload Deployment and Retrieval System (the RMS arm: modes, panel A8U, displays, camera overlay), game controllers (any number of sticks, pedals, gamepads, FPV radios), UNIV PTG tracking, playback of panel events, build scripts, unit tests and a build pipeline. Details, the test list and the builds: [DEV_BUILD.md](DEV_BUILD.md), the builds are in the *Releases* of this repository.
> - **Part of the code was written with the help of AI** (Claude Code). It was built and unit-tested, but not tested for long in the simulator yet. Please report what you find.
> - **Licensing:** See the component notices and the [license review](#license). The original credits are kept below.
>
> **Неофициальный форк [GLS-SSV/SSV](https://github.com/GLS-SSV/SSV), тестовая версия 1.17-dev (на основе SSV v1.16).** Это не официальный релиз Space Shuttle Vessel и не продукт команды GLS-SSV. Что добавлено: рука RMS (режимы, панель A8U, дисплеи, накладка на мониторе), игровые контроллеры, наведение UNIV PTG, запись нажатий в playback, скрипты сборки, тесты и конвейер. Подробности, список проверок и сборки: [DEV_BUILD_RU.md](DEV_BUILD_RU.md), сборки лежат в *Releases*. **Часть кода написана с помощью ИИ** (Claude Code), собрана и покрыта юнит-тестами, в симуляторе пока проверена мало: сообщайте о найденном. Лицензии компонентов и проверка совместимости описаны в разделе [License](#license), авторы оригинала указаны ниже.

![SSV logo](./Doc/Space%20Shuttle%20Vessel/Images/logo1000.png)

# Space Shuttle Vessel
Space Shuttle Vessel (SSV) is an addon for Orbiter Space Flight Simulator (https://github.com/orbitersim/orbiter). The purpose of this addon is to simulate NASA’s Space Transportation System Program as much as possible. Currently only some elements have been completed and work on others is ongoing.

![Launch](./Doc/Space%20Shuttle%20Vessel/Images/launch.png)
![Upper stage being deployed in orbit](./Doc/Space%20Shuttle%20Vessel/Images/orbit.png)
![Landing viewed from the HUD](./Doc/Space%20Shuttle%20Vessel/Images/landing.png)

This release of SSV is for use in Orbiter 2024.

**This branch is a development version (1.17-dev)** with the PDRS (RMS) and game controller work: see [DEV_BUILD.md](DEV_BUILD.md) (English) or [DEV_BUILD_RU.md](DEV_BUILD_RU.md) (Russian) for what is new, how to test it and the builds.


# Installation
1. Install Orbiter 2024.

2. Install the required addons:

	Antelope Valley scenery pack (https://www.orbiter-forum.com/resources/orbiter-2016-high-resolution-texture-packs.5676/)

3. Extract the SSV files into your Orbiter installation folder, overwriting any existing files.
WARNING: The SSV installation overwrites the default Base.cfg and Earth.cfg files.

4. Install the "SSV_Font_A" and "SSV_Font_B" fonts, located in the "<Orbiter installation>\Install\Space Shuttle Vessel" directory, by opening them and selecting "Install". After successful installation the files can be deleted.

5. The displays in SSV require the MFD resolution of 512 x 512 (Orbiter Launchpad > Extra > Instruments and panels > MFD parameter configuration > MFD texture size).

6. The local light sources have to be enabled for the external lights in SSV to work (Orbiter Launchpad > Visual effects > Local light sources, and additionally in D3D9 Orbiter Launchpad > Video > Advanced > Local lights).

7. For a better visual experience, using the D3D9 graphics client is strongly recommended, although not required. If using the D3D9 graphics client, the "Disable near clip plane compatibility mode" option in the D3D9 Advanced Setup dialog (Orbiter Launchpad > Video > Advanced) should be checked.

NOTE: If you encounter the error "msvcp140.dll is missing" you need to download the Microsoft Visual C++ Redistributable for Visual Studio 2017.


## Optional addons
It is recommended the installation of the excellent Shuttle FDO MFD (https://github.com/indy91/Shuttle-FDO-MFD) by indy91, which performs the calculations done by the Flight Dynamics Officers in Mission Control, allowing an accurate rendezvous profile simulation, as well as targeting a deorbit burn to land at a chosen runway.


## Known issues
A compatibility issue has been identified with the addon "Attachment Manager", so it might have to be disabled for SSV to work properly.


# Credits
Space Shuttle Vessel is based on revision 3242 of Space Shuttle Ultra (svn://orbiter-radio.co.uk/shuttleultra).

The SSV vessels load JSON files with cJSON library by Dave Gamble and cJSON contributors (https://github.com/DaveGamble/cJSON), included in the code. The Mission Editor loads and saves JSON files with Json.NET by James Newton-King (https://www.newtonsoft.com/json).

Large parts of the launch autopilot were copied (with minor modifications) from PEG MFD.

Some of the attitude control code was derived from Attitude MFD V3.

Vandenberg base uses part of the VandenbergAFB-2006 addon (https://www.orbiter-forum.com/resources/vandenbergafb-2006.3523/) by Usonian.

The SurfaceRoving class is based on the GeneralVehicle addon (https://www.orbiter-forum.com/resources/generalvehicle.3158/) by Fred18.

The file "circuit_breaker.wav" comes from Project Apollo - NASSP (https://github.com/orbiternassp/NASSP).


# License
The original SSV license text is [GNU GPL v2](SSV-LICENSE.txt). Individual SSV source notices generally permit GPL version 2 or any later version. The imported [SSV-Checklist 1.2 author notice](Doc/SSV/Checklists/UPSTREAM_README.md) explicitly grants GPL version 2 or later for the add-on; the repository also supplies the [GNU GPL v3 text](Doc/SSV/Checklists/LICENSE.txt). The NASSP-derived code retains its original GPLv2-or-later notices, including the BasicExcel copyright. The [FSF GPLv3 compatibility guide](https://www.gnu.org/licenses/quick-guide-gplv3.html) explains why these later-version grants permit combination under GPLv3. The Checklist author grant also permits integration under GPLv2, so the Checklist integration does not itself require an upgrade of SSV's licensing.

The dev.5.1 source inventory found no express GPLv2-only wording in the scanned Orbitersdk C/C++/C# files (493 with express later-version notices, 366 with no notice in the first 12 KB). Of the latter, 342 paths originate from upstream SSV through commit `2176cf0`; 330 of 352 implementation-like files have matching later-version headers. Upstream's project-level GPLv2 text and credits do not establish later-version permission for every unmarked file. The remaining unmatched implementations include upstream CT animation code, Mission Editor calculations and generated files, VCAI, MDU displays, VAB code, the HST derivative and fork tests. A wider GPLv3 declaration needs confirmation of the applicable original grants.

The audit also found a concrete compatibility issue outside the Checklist code. `SSVlib/include/SurfaceRoving.h` credits Fred18's GeneralVehicle, whose author [published non-commercial conditions for its code and parts](https://www.orbiter-forum.com/threads/generalvehicle.35059/post-536715). The author permits use of parts with attribution and accessible source, subject to the commercial restriction. This restriction conflicts with the commercial redistribution rights granted by the GPL unless a separate compatible permission applies. GLS also [confirmed the origin of SurfaceRoving](https://www.orbiter-forum.com/threads/ssu-crawler-transporter-development.2178/page-15) in July 2019. No separate commercial or GPL-compatible grant to GLS, SSU or SSV was found in the public sources or retained notices. CT and OTS are the direct callers of SurfaceRoving and are separate vessel DLLs referencing the common static SSVlib. The SSV_OV project has no direct dependency on CT/OTS; the local SSV_OV and CT PE import tables contain no other SSV vessel DLL. The standard build includes CT and the separate OTS project may be packaged if a previously built DLL is present (the packaging script matches `Modules/SSV_*.dll`). These findings distinguish the independent orbiter implementation, including Checklist and OrbitDAP, from the GeneralVehicle-derived source; a complete package-wide GPLv3 grant remains unestablished. Static object inclusion in SSV_OV was not independently determined by a link map. The exact upstream grants for the PEG and AttitudeMFD-derived portions and BasicExcel's original distribution also remain unverified. These are provenance or permission questions for the respective authors before a distribution-wide GPLv3 change. The original component notices and license texts remain in place.

cJSON, Newtonsoft.Json, CommunityToolkit.Mvvm and the current [Orbiter SDK](https://github.com/orbitersim/orbiter/blob/main/LICENSE) have permissive terms. The HST(EX) binaries, derived `SSV_HST.cpp` and associated resources retain the terms and limited redistribution permission documented in [third_party/HST_EX/README.md](third_party/HST_EX/README.md), `Meshes/HST_EX/CREDITS.txt` and the original credits. Checklist spreadsheets, textures, fonts and other third-party assets retain their applicable original terms; no independent GPLv3 permissions have been inferred from source-code notices. LDEF and STS-32 materials remain private.

The next dev.5.1 release notes should thank **airqualityanthony** for SSV-Checklist and the **Project Apollo NASSP team** for the checklist implementation and associated contributions.


# Disclaimer
The SSV team is not responsible for any crashes or other problems caused by this addon. Use at your own risk.
