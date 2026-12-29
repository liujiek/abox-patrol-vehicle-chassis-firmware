using System;
using System.Collections.Generic;

// Offline .NET Framework tests. Only the decoder and in-memory byte streams are used.
internal static class FollowMeProtocolTests
{
    static void Check(bool ok, string test)
    {
        if (!ok) throw new InvalidOperationException(test);
    }

    static bool Near(double actual, double expected) { return Math.Abs(actual - expected) < 0.00001; }

    static int Crc(byte[] data, int length)
    {
        int crc = 0xffff;
        for (int i = 0; i < length; i++) {
            crc ^= data[i];
            for (int j = 0; j < 8; j++) crc = (crc >> 1) ^ ((crc & 1) == 0 ? 0 : 0xa001);
        }
        return crc;
    }

    static byte[] Message(int type, int length, int count, long us, params float[] values)
    {
        byte[] bytes = new byte[length + 2];
        bytes[0] = (byte)type;
        bytes[1] = (byte)length;
        Array.Copy(BitConverter.GetBytes(us), 0, bytes, 2, 7);
        bytes[9] = (byte)count;
        for (int i = 0; i < values.Length; i++)
            BitConverter.GetBytes(values[i]).CopyTo(bytes, 10 + 4 * i);
        return bytes;
    }

    static byte[] Frame(params byte[][] messages)
    {
        var bytes = new List<byte> { 0xaa, 6, 4, 0x83, 0xe3, 0xa1, 0x65, 0x44, 0x9e, 0, 0 };
        foreach (byte[] message in messages) bytes.AddRange(message);
        bytes[9] = checked((byte)(bytes.Count - 11));
        bytes.AddRange(BitConverter.GetBytes((ushort)Crc(bytes.ToArray(), bytes.Count)));
        return bytes.ToArray();
    }

    static void Push(FollowMeDecoder d, long ms, byte[] frame) { d.Feed(frame, frame.Length, ms); }

    static void VendorExample()
    {
        const string hex = "AA 06 04 83 E3 A1 65 44 9E 16 00 2A 14 15 CD 5B 07 00 00 00 0B CD CC 0C 40 33 33 53 40 CD CC 8C 40 35 DE";
        byte[] angle = Array.ConvertAll(hex.Split(' '), x => Convert.ToByte(x, 16));
        Check(Crc(angle, angle.Length - 2) == 0xde35, "vendor CRC16/MODBUS");
        var d = new FollowMeDecoder();
        Check(d.LastFrameMs == -1 && d.LastPairMs == -1 && d.LastRangeMs == -1, "initial times");
        Push(d, 50, angle);
        Check(d.Frames == 1 && d.LastAngleMs == 50 && d.LastPositionMs == -1 && d.Pairs == 0 &&
              Near(d.RawDistance, 2.2) && Near(d.RawAzimuth, 3.3) && Near(d.RawElevation, 4.4), "vendor angle");
        byte[] position = Frame(Message(0x1d, 38, 11, 123459789, -1.5f, 2, 3));
        Push(d, 53, position);
        Check(d.Pairs == 1 && d.PairCountId == 11 && d.LastPairMs == 53 && d.LastPositionMs == 53 &&
              d.X == -1.5 && d.Y == 2 && d.Z == 3 && Near(d.Azimuth, 3.3) && Near(d.Elevation, 4.4) &&
              Near(d.Distance, 2.2), "angle then position 3 ms apart");
        Push(d, 70, angle);
        Push(d, 71, position);
        Check(d.LastFrameMs == 71 && d.LastAngleMs == 50 && d.LastPositionMs == 53 &&
              d.Pairs == 1 && d.LastPairMs == 53, "duplicates do not refresh measurements");
    }

    static void StreamRecovery()
    {
        byte[] shortRange = Frame(Message(0x2e, 13, 8, 1000000, 3.25f));
        byte[] longRange = Frame(Message(0x2e, 17, 9, 1010000, 5.75f));
        byte[] corrupt = (byte[])longRange.Clone();
        corrupt[corrupt.Length - 1] ^= 1;
        byte[] pair = Frame(Message(0x1d, 38, 9, 1010000, 1, -2, 3), new byte[] { 0xf0, 1, 42 },
                            Message(0x2a, 20, 9, 1013000, 4, -20, 5));
        var d = new FollowMeDecoder();
        Push(d, 1, shortRange);
        Check(d.Range == 3.25 && d.LastRangeMs == 1 && d.LastPairMs == -1, "13-byte range");
        var stream = new List<byte> { 1, 2, 0xaa, 0 };
        stream.AddRange(corrupt);
        stream.AddRange(pair);
        stream.AddRange(longRange);
        var random = new Random(42);
        for (int i = 0; i < stream.Count;) {
            int n = Math.Min(random.Next(1, 17), stream.Count - i);
            byte[] scratch = new byte[n + 7];
            stream.CopyTo(i, scratch, 0, n);
            d.Feed(scratch, n, 2);
            i += n;
        }
        Check(d.CrcErrors == 1 && d.Frames == 3 && d.Pairs == 1 && d.Y == -2 && d.Azimuth == -20 &&
              d.Distance == 4 && d.Range == 5.75 && d.LastRangeMs == 2, "fragmented recovery and 17-byte range");
        byte[] invalid = Frame(Message(0x2e, 13, 10, 1020000, 99), new byte[] { 0x2a, 20, 0 });
        long errors = d.FormatErrors;
        Push(d, 3, invalid);
        Push(d, 4, Frame(Message(0x2e, 17, 11, 1030000, float.NaN)));
        Check(d.FormatErrors == errors + 2 && d.Range == 5.75 && d.LastRangeMs == 2 &&
              d.LastFrameMs == 2, "invalid TLV or non-finite reading must not change measurements");
    }

    static void Pairing()
    {
        var d = new FollowMeDecoder();
        var joined = new List<byte>();
        foreach (int id in new[] { 255, 0 }) {
            long us = id == 255 ? 2000000 : 2020000;
            joined.AddRange(Frame(Message(0x1d, 38, id, us, id, 2, 3)));
            joined.AddRange(Frame(Message(0x2a, 20, id, us + 3000, 4, 5, 6)));
        }
        Push(d, 100, joined.ToArray());
        Check(d.Frames == 4 && d.Pairs == 2 && d.PairCountId == 0 && d.X == 0, "joined frames and counter wrap");
        Push(d, 101, Frame(Message(0x1d, 38, 1, 2040000, 12, 13, 14)));
        Push(d, 102, Frame(Message(0x2a, 20, 2, 2043000, 15, 16, 17)));
        byte[] other = Frame(Message(0x2a, 20, 1, 2043000, 15, 16, 17));
        other[3] ^= 1;
        BitConverter.GetBytes((ushort)Crc(other, other.Length - 2)).CopyTo(other, other.Length - 2);
        Push(d, 102, other);
        Push(d, 103, Frame(Message(0x1d, 38, 3, 2060000, 18, 19, 20)));
        Push(d, 104, Frame(Message(0x2a, 20, 3, 2080000, 21, 22, 23)));
        Push(d, 105, Frame(Message(0x1d, 38, 4, 2100000, 24, 25, 26)));
        Push(d, 500, Frame(Message(0x2a, 20, 4, 2103000, 27, 28, 29)));
        Check(d.RawX == 24 && d.RawAzimuth == 28 && d.LastAngleMs == 500 && d.Pairs == 2 &&
              d.PairCountId == 0 && d.LastPairMs == 100 && d.X == 0 && d.Azimuth == 5,
              "wrong counter, UID, module time or host time must not refresh paired data");
    }

    static void RangeOnlyThenPosition()
    {
        // Rebuild frames using rounded fields from a COM7 sample, not a raw capture.
        var d = new FollowMeDecoder();
        Push(d, 0, Frame(Message(0x2e, 17, 105, 517825095, 0.16f)));
        Check(d.LastPairMs == -1 && double.IsNaN(d.X) && double.IsNaN(d.Azimuth),
              "a range cannot determine direction");
        Push(d, 20, Frame(Message(0x1d, 38, 106, 517845095, 0.0289f, -0.0611f, 0.1382f)));
        Push(d, 23, Frame(Message(0x2a, 20, 106, 517848099, 0.1539f, 11.7985f, -23.8484f)));
        double norm = Math.Sqrt(d.X * d.X + d.Y * d.Y + d.Z * d.Z);
        Check(d.Pairs == 1 && d.PairCountId == 106 && d.Y < 0 && Near(d.Azimuth, 11.7985) &&
              Near(d.Elevation, -23.8484) && Math.Abs(norm - d.Distance) < 0.0002,
              "signed coordinates, angle, and paired distance");
        Push(d, 600, Frame(Message(0x2e, 17, 107, 518425095, 0.42f)));
        Check(d.LastRangeMs == 600 && d.LastPairMs == 23 && d.LastPositionMs == 20 &&
              d.LastAngleMs == 23 && Near(d.Distance, 0.1539) && Near(d.Range, 0.42),
              "independent ranging cannot renew a previous direction");
    }

    public static void Main()
    {
        VendorExample();
        StreamRecovery();
        Pairing();
        RangeOnlyThenPosition();
        Console.WriteLine("PASS FollowMe protocol (offline)");
    }
}
