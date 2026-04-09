"""
extract_audio_to_wav.py

Extracts analog audio channels from a Blackrock NSx file and saves each
channel as a normalized 32-bit float WAV file.

Usage:
    python extract_audio_to_wav.py <path_to_nsx_file>

Example:
    python extract_audio_to_wav.py data/NSP-datafile001.ns6

Requirements:
    pip install soundfile numpy
"""

import sys
import numpy as np
import soundfile as sf
from brpylib import NsxFile
from collections import defaultdict

if len(sys.argv) < 2:
    print("Usage: python3 extract_audio_to_wav.py <path_to_nsx_file>")
    sys.exit(1)

filepath = sys.argv[1]

data = NsxFile(filepath).getdata()
fs = int(data['samp_per_s'])
channels = defaultdict(list)

for segment in data['data']:
    seg = np.array(segment, dtype=np.float32)
    for ch_idx, elec_id in enumerate(data['elec_ids']):
        channels[elec_id].append(seg[ch_idx].flatten())

for elec_id, segments in channels.items():
    sig = np.concatenate(segments)
    max_val = np.max(np.abs(sig))
    if max_val == 0:
        print(f"Skipping channel_{elec_id}.wav (silent)")
        continue
    sf.write(f'channel_{elec_id}.wav', sig / max_val, fs, format='WAV', subtype='FLOAT')
    print(f"Saved channel_{elec_id}.wav ({len(sig)/fs:.1f}s)")