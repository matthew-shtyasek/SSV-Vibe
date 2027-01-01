"""Makes tests/harness/VesselFake.cpp: the list of the subsystems of the whole vessel for the stand of the tests, taken from Atlantis::CreateSubsystems (OV/Atlantis.cpp).

The stand (Orbitersdk/Space Shuttle Vessel/tests/harness) does not compile Atlantis.cpp, so it needs its own function that makes the subsystems in the same order
(Shuttle::AddVessel). This script makes it from the real one, so that the two lists do not drift apart.

Usage:  python tools/gen-harness-vessel.py          writes the file
        python tools/gen-harness-vessel.py --check  exits with 1 if the file is not what the script makes (CI)
"""
import os
import re
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
VESSEL = os.path.join(REPO, 'Orbitersdk', 'Space Shuttle Vessel')
ATLANTIS = os.path.join(VESSEL, 'OV', 'Atlantis.cpp')
OUT = os.path.join(VESSEL, 'tests', 'harness', 'VesselFake.cpp')

# the members of the vessel that the stand keeps in its wiring (Wiring of OrbiterFake.h)
WIRING = [
    (r'pAPU\[(\d)\]', r'wiring.apu[\1]'),
    (r'pCabinLighting', 'wiring.cabinLighting'),
    (r'pRCSFeed', 'wiring.rcsFeed'),
    (r'pPowerSystem', 'wiring.power'),
    (r'pPRSD', 'wiring.prsd'),
    (r'pIDP\[(\d)\]', r'wiring.idp[\1]'),
    (r'pMTU', 'wiring.mtu'),
    (r'pSimpleGPC2', 'smGpc'),
    (r'pSimpleGPC5', 'bfsGpc'),
    (r'pSimpleGPC', 'gncGpc'),
]

# local variables that the real function keeps in members of the vessel
LOCALS = [
    ('mps::HeSysEng* heEng[3];', r'pHeEng\[(\d)\]', r'heEng[\1]'),
    ('mps::HeSysPneu* hePneu;', r'pHePneu', 'hePneu'),
]

# the classes whose header has another name
HEADER_OF = {'RadarAltimeter': 'RA'}

BUS = [("SimpleGPC1", 1), ("SimpleGPC2", 2), ("SimpleGPC5", 5), ("EIU1", 17), ("EIU2", 23), ("EIU3", 24), ("HUD1", 6), ("HUD2", 9),
       ("SimpleMDM_FF1", 25), ("SimpleMDM_FF2", 26), ("SimpleMDM_FF3", 27), ("SimpleMDM_FF4", 28),
       ("SimpleMDM_FA1", 19), ("SimpleMDM_FA2", 20), ("SimpleMDM_FA3", 21), ("SimpleMDM_FA4", 22),
       ("SimpleMDM_PF1", 29), ("SimpleMDM_PF2", 30),
       ("SimpleMDM_OF1", 10), ("SimpleMDM_OF2", 11), ("SimpleMDM_OF3", 12), ("SimpleMDM_OF4", 13),
       ("SimpleMDM_OA1", 14), ("SimpleMDM_OA2", 15), ("SimpleMDM_OA3", 16)]


def body_of_create_subsystems():
    src = open(ATLANTIS, 'rb').read().decode('latin-1').replace('\r\n', '\n')
    a = src.index('void Atlantis::CreateSubsystems( void )')
    b = src.index('\nvoid Atlantis::CreatePanels')
    body = src[a:b]
    body = body[body.index('{') + 1: body.rindex('return;')]
    out = []
    for line in body.split('\n'):
        # The fake vessel doesn't use Atlantis's cached launch/ATVC callbacks.
        if re.fullmatch(r'\s*RefreshGncSoftwareBindings\(\);', line):
            continue
        if re.match(r'\s*(pRSLS|pMPS_ATVC_CMD_SOP|pSSME_SOP) = ', line) or re.match(r'\s*assert\(', line):
            continue
        line = line.replace('psubsystems', 'director').replace('pMission->', 'missionData->')
        line = line.replace('struct mission::MissionPayloads missionpl', 'const mission::MissionPayloads& missionpl')
        line = line.replace('mps::SSME* pSSME[3];', 'mps::SSME* ssme[3];').replace('pSSME[', 'ssme[')
        line = re.sub(r'pHeEng\[(\d)\]', r'heEng[\1]', line)
        line = line.replace('pHePneu', 'hePneu')
        # the members that the vessel assigns in AddSubsystem( member = new ... )
        m = re.search(r'AddSubsystem\(\s*(p\w+(?:\[\d\])?)\s*=\s*', line)
        if m:
            name = m.group(1)
            target = None
            for pat, rep in WIRING:
                if re.fullmatch(pat, name):
                    target = re.sub(pat, rep, name)
                    break
            if target is None and name.startswith('pHeEng'):
                target = re.sub(r'pHeEng\[(\d)\]', r'heEng[\1]', name)
            elif target is None and name == 'pHePneu':
                target = 'hePneu'
            elif target is None and name.startswith('pSSME'):
                target = 'ssme' + name[len('pSSME'):]
            line = re.sub(r'AddSubsystem\(\s*' + re.escape(name) + r'\s*=\s*', 'AddSubsystem( ' + (target + ' = ' if target else ''), line)
        out.append(line)
    text = '\n'.join(out)
    # the declarations of the local variables
    text = text.replace('director->AddSubsystem( heEng[0] =', 'mps::HeSysEng* heEng[3];\n\tdirector->AddSubsystem( heEng[0] =', 1)
    text = text.replace('director->AddSubsystem( hePneu =', 'mps::HeSysPneu* hePneu;\n\tdirector->AddSubsystem( hePneu =', 1)
    # the active latches are not kept
    text = re.sub(r'pActiveLatches\[i\] = ', '', text)
    return text


def includes_for(text):
    """The headers of the classes that the body makes."""
    names = sorted(set(re.findall(r'new ((?:\w+::)*\w+)\(', text)))
    found = set()
    for full in names:
        cls = full.split('::')[-1]
        cls = HEADER_OF.get(cls, cls)
        for folder in ['OV', 'OV/dps', 'OV/mps', 'OV/oms', 'OV/comm', 'OV/gnc', 'OV/eva_docking', 'OV/eps']:
            h = os.path.join(VESSEL, folder, cls + '.h')
            if os.path.exists(h):
                found.add('#include "../../' + folder + '/' + cls + '.h"')
                break
    found.add('#include "../../OV/dps/SimpleBTU.h"')
    found.add('#include "../../OV/dps/SimpleShuttleBus.h"')
    found.add('#include "../../OV/mps/HeliumSystem.h"')
    found.add('#include "../../OV/mps/SSME.h"')
    return '\n'.join(sorted(found))


def make():
    body = body_of_create_subsystems()
    bus = ['\t\t// the shuttle bus (Atlantis connects the units after it has made them: the terminal numbers are the ones of the vessel)',
           '\t\tbus = new dps::SimpleShuttleBus();',
           '\t\tauto connect = [this]( const char* name, unsigned short terminal )',
           '\t\t{',
           '\t\t\tdps::SimpleBTU* btu = dynamic_cast<dps::SimpleBTU*>(director->GetSubsystemByName( name ));',
           '\t\t\tif (btu != NULL) bus->ConnectTo( btu, terminal );',
           '\t\t};']
    bus += ['\t\tconnect( "%s", %d );' % (n, t) for n, t in BUS]
    body = body.replace('\n\t', '\n\t\t').replace('\n}', '\n\t\t}')
    code = (
        '// The subsystems of the whole vessel for the stand of the tests: the list of Atlantis::CreateSubsystems (OV/Atlantis.cpp), in the same order.\n'
        '// GENERATED by tools/gen-harness-vessel.py (do not edit; the CI checks that the file is what the script makes).\n'
        '#include "Shuttle.h"\n'
        '// (Atlantis.cpp is compiled at level 3 of the warnings: the conversions of the literals of its constructors are not ours)\n'
        '#pragma warning(disable: 4244)\n'
        + includes_for(body) + '\n\n'
        'namespace fake\n{\n'
        '\tvoid Shuttle::AddVessel( void )\n\t{\n'
        '\t\tif (missionData == NULL) missionData = new mission::Mission( "" );\n'
        '\t\twiring.mission = missionData;\n'
        '\t\tWire( sts, wiring );\n'
        + body.rstrip() + '\n\n'
        + '\n'.join(bus) + '\n\n'
        '\t\t// the pointers that the fixture keeps\n'
        '\t\trms = dynamic_cast<RMS*>(director->GetSubsystemByName( "PORT_RMS" ));\n'
        '\t\tplmpm = dynamic_cast<Payload_MPM*>(director->GetSubsystemByName( "STBD_MPM_PL" ));\n'
        '\t\tspds = dynamic_cast<SPDS*>(director->GetSubsystemByName( "SPDS" ));\n'
        '\t\tbay = dynamic_cast<PayloadBay*>(director->GetSubsystemByName( "PayloadBay" ));\n'
        '\t\tgear = dynamic_cast<LandingGear*>(director->GetSubsystemByName( "LandingGear" ));\n'
        '\t\taero = dynamic_cast<AeroSurfaces*>(director->GetSubsystemByName( "AeroSurfaces" ));\n'
        '\t\tchute = dynamic_cast<DragChute*>(director->GetSubsystemByName( "DragChute" ));\n'
        '\t\tprobes = dynamic_cast<AirDataProbes*>(director->GetSubsystemByName( "AirDataProbes" ));\n'
        '\t\ttvc = dynamic_cast<MPS_TVC*>(director->GetSubsystemByName( "MPS_TVC" ));\n'
        '\t\teps = wiring.power;\n'
        '\t\twiring.director = director;\n'
        '\t\tWire( sts, wiring );\n'
        '\t\tSetMPMs( rms, plmpm );\n'
        '\t\tif (rms != NULL) rms->CreateAttachment();\n'
        '\t\tif (plmpm != NULL) plmpm->CreateAttachment();\n'
        '\t\tif (spds != NULL) spds->CreateAttachment();\n'
        '\t\tif (bay != NULL) bay->CreateAttachments();\n'
        '\t}\n}\n')
    return code


if __name__ == '__main__':
    code = make()
    if '--check' in sys.argv:
        current = open(OUT, 'rb').read().decode('utf-8').replace('\r\n', '\n') if os.path.exists(OUT) else ''
        if current != code:
            print('tests/harness/VesselFake.cpp is not what tools/gen-harness-vessel.py makes: run the script')
            sys.exit(1)
        print('VesselFake.cpp is up to date')
    else:
        open(OUT, 'w', encoding='utf-8', newline='\r\n').write(code)
        print('written', OUT)
