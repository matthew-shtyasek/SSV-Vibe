"""Deterministic quiet non-musical paper and removable-clip sound effects."""
import math
import random
import struct
import wave
from pathlib import Path

ROOT=Path(__file__).resolve().parent.parent/'Sound/_CustomVesselsSounds/SSV'
RATE=22050


def write(name, duration, seed, clip=False):
    rng=random.Random(seed)
    samples=[]
    previous=low=0.0
    for i in range(round(duration*RATE)):
        t=i/RATE
        noise=rng.uniform(-1,1)
        low=.86*low+.14*noise
        high=noise-previous
        previous=noise
        envelope=math.sin(math.pi*min(1,t/duration))**2
        if clip:
            envelope*=.6+.4*math.sin(380*t)**2
            sample=.11*high*envelope+.06*math.sin(680*t)*math.exp(-t*45)
        else:
            envelope*=.50+.50*math.sin(49*t)**2
            sample=(.08*high+.16*low)*envelope
        samples.append(round(max(-1,min(1,sample))*32767))
    with wave.open(str(ROOT/name),'wb') as sound:
        sound.setnchannels(1)
        sound.setsampwidth(2)
        sound.setframerate(RATE)
        sound.writeframes(struct.pack(f'<{len(samples)}h',*samples))


write('FDF_page.wav',.24,109)
write('FDF_clip.wav',.14,112,True)
