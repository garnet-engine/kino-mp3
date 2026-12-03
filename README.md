# kino-mp3

Pure-Crystal streaming MPEG-1/2/2.5 Layer III (MP3) audio encoder and decoder operating directly on Crystal `IO` streams.

## Features

- Zero C or FFmpeg runtime dependencies
- Streaming `IO` CBR encoder (32-band PQMF, 36-point MDCT, anti-alias butterfly, ISO/IEC 11172-3 Huffman tables)
- Streaming `IO` decoder (ID3v2/ID3v1/Xing/VBRI skipping, bit reservoir, Mid-Side stereo, alias reduction, long/start/short/stop IMDCT, PQMF synthesis)
