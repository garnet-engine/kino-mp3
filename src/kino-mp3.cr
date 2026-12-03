module Kino::MP3
  class Error < Exception
  end

  record Decoded, samples : Slice(Float32), sample_rate : Int32, channels : Int32 do
    def frames : Int32
      @channels > 0 ? @samples.size // @channels : 0
    end
  end
end

require "./kino-mp3/tables"
require "./kino-mp3/huffman_tables"
require "./kino-mp3/bitstream"
require "./kino-mp3/encoder"
require "./kino-mp3/decoder"
