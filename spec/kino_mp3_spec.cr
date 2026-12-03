require "spec"
require "json"
require "../src/kino-mp3"

# Computes peak normalized cross-correlation (allowing codec group delay) between
# two signals to verify waveform accuracy independent of MP3 filterbank latency.
private def max_correlation(a : Slice(Float32), b : Slice(Float32), stride : Int32, offset : Int32, max_lag : Int32 = 2500) : Float64
  n = Math.min(a.size // stride, b.size // stride) - max_lag - 100
  return 0.0 if n <= 200
  start = 1500
  win = Math.min(4000, n - start)
  best = 0.0
  (0..max_lag).each do |lag|
    dot = 0.0
    ea = 0.0
    eb = 0.0
    win.times do |i|
      va = a[(start + i) * stride + offset].to_f64
      vb = b[(start + i + lag) * stride + offset].to_f64
      dot += va * vb
      ea += va * va
      eb += vb * vb
    end
    if ea > 1e-6 && eb > 1e-6
      c = dot / Math.sqrt(ea * eb)
      best = c if c > best
    end
  end
  best
end

describe Kino::MP3 do
  it "encodes and decodes stereo 48 kHz MP3 over IO streams with >0.98 waveform correlation" do
    frames = 12_000
    samples = Slice(Float32).new(frames * 2) do |i|
      f = i // 2
      ch = i % 2
      freq = ch == 0 ? 440.0 : 660.0
      (Math.sin(2.0 * Math::PI * freq * f / 48_000.0) * 0.55).to_f32
    end

    io = IO::Memory.new
    Kino::MP3.encode(io, samples, sample_rate: 48_000, channels: 2, bitrate: 192_000)
    io.rewind
    dec = Kino::MP3.decode(io)
    dec.sample_rate.should eq(48_000)
    dec.channels.should eq(2)
    dec.frames.should be >= frames

    corr_l = max_correlation(samples, dec.samples, 2, 0)
    corr_r = max_correlation(samples, dec.samples, 2, 1)
    corr_l.should be > 0.98
    corr_r.should be > 0.98
  end

  it "produces valid MP3s decoded by ffmpeg AND decodes real libmp3lame MP3s accurately" do
    ffmpeg = Process.find_executable("ffmpeg")
    ffprobe = Process.find_executable("ffprobe")
    next unless ffmpeg && ffprobe

    frames = 16_000
    samples = Slice(Float32).new(frames * 2) do |i|
      f = i // 2
      ch = i % 2
      freq = ch == 0 ? 330.0 : 495.0
      (Math.sin(2.0 * Math::PI * freq * f / 44_100.0) * 0.5).to_f32
    end

    kino_mp3 = File.tempfile("kino-mp3-enc", ".mp3")
    lame_mp3 = File.tempfile("lame-mp3-enc", ".mp3")
    ref_pcm = File.tempfile("kino-mp3-ref", ".f32")
    begin
      File.open(kino_mp3.path, "wb") do |io|
        Kino::MP3.encode(io, samples, sample_rate: 44_100, channels: 2, bitrate: 192_000)
      end

      # 1. ffprobe validates our MP3
      probe_out = IO::Memory.new
      Process.run(ffprobe, ["-v", "error", "-show_streams", "-of", "json", kino_mp3.path],
        output: probe_out, error: Process::Redirect::Close).success?.should be_true
      s = JSON.parse(probe_out.to_s)["streams"][0]
      s["codec_name"].as_s.should eq("mp3")
      s["sample_rate"].as_s.should eq("44100")
      s["channels"].as_i.should eq(2)

      # 2. ffmpeg decodes our MP3 to raw f32le PCM and matches original waveform!
      err = IO::Memory.new
      Process.run(ffmpeg, ["-y", "-v", "error", "-i", kino_mp3.path, "-f", "f32le", "-ac", "2", "-ar", "44100", ref_pcm.path],
        output: Process::Redirect::Close, error: err).success?.should be_true
      err.to_s.strip.should eq("")
      raw_bytes = File.read(ref_pcm.path).to_slice
      ff_samples = Slice(Float32).new(raw_bytes.size // 4) do |k|
        IO::ByteFormat::LittleEndian.decode(Float32, raw_bytes[k * 4, 4])
      end
      max_correlation(samples, ff_samples, 2, 0).should be > 0.98
      max_correlation(samples, ff_samples, 2, 1).should be > 0.98

      # 3. Encode with real libmp3lame (with ID3v2 header, MS stereo, bit reservoir) and decode with Kino::MP3!
      Process.run(ffmpeg, ["-y", "-v", "error", "-f", "f32le", "-ar", "44100", "-ac", "2", "-i", ref_pcm.path,
                           "-metadata", "title=KinoTest", "-c:a", "libmp3lame", "-b:a", "192k", lame_mp3.path],
        output: Process::Redirect::Close, error: err).success?.should be_true
      lame_dec = File.open(lame_mp3.path, "rb") { |io| Kino::MP3.decode(io) }
      lame_dec.sample_rate.should eq(44_100)
      lame_dec.channels.should eq(2)
      max_correlation(samples, lame_dec.samples, 2, 0).should be > 0.98
      max_correlation(samples, lame_dec.samples, 2, 1).should be > 0.98
    ensure
      kino_mp3.delete
      lame_mp3.delete
      ref_pcm.delete
    end
  end
end
