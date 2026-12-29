using System;

// A02 uplink, little-endian. Feed and read the decoder on the same thread.
public sealed class FollowMeDecoder
{
    public long Frames { get; private set; }
    public long CrcErrors { get; private set; }
    public long FormatErrors { get; private set; }
    public long Pairs { get; private set; }
    public long LastFrameMs { get; private set; }
    public long LastPositionMs { get; private set; }
    public long LastAngleMs { get; private set; }
    public long LastRangeMs { get; private set; }
    public long LastPairMs { get; private set; }

    public int PairCountId { get; private set; }
    public double X { get; private set; }
    public double Y { get; private set; }
    public double Z { get; private set; }
    public double Azimuth { get; private set; }
    public double Elevation { get; private set; }
    public double Distance { get; private set; }
    public double Range { get; private set; }
    public double RawX { get; private set; }
    public double RawY { get; private set; }
    public double RawZ { get; private set; }
    public double RawAzimuth { get; private set; }
    public double RawElevation { get; private set; }
    public double RawDistance { get; private set; }

    private const int Position = 0x1D, Spherical = 0x2A, Ranging = 0x2E;
    private const int MaxPayload = 242, Header = 11;
    private const long MaxDeviceSkewUs = 10000, MaxArrivalSkewMs = 250;
    private readonly byte[] buffer = new byte[Header + MaxPayload + 2];
    private int used;

    // Messages can be interleaved across frames. The 8-bit count alone wraps.
    private sealed class Sample
    {
        public long Uid, DeviceUs, ArrivalMs;
        public float A, B, C;
        public bool Paired;
    }

    private readonly Sample[] positions = new Sample[256];
    private readonly Sample[] angles = new Sample[256];
    private readonly Sample[] ranges = new Sample[256];

    public FollowMeDecoder()
    {
        LastFrameMs = LastPositionMs = LastAngleMs = LastRangeMs = LastPairMs = -1;
        PairCountId = -1;
        X = Y = Z = Azimuth = Elevation = Distance = Range = double.NaN;
        RawX = RawY = RawZ = RawAzimuth = RawElevation = RawDistance = double.NaN;
    }

    public void Feed(byte[] data, int count, long nowMs)
    {
        if (data == null) throw new ArgumentNullException("data");
        if (count < 0 || count > data.Length) throw new ArgumentOutOfRangeException("count");
        int offset = 0;
        while (offset < count)
        {
            int take = Math.Min(buffer.Length - used, count - offset);
            Buffer.BlockCopy(data, offset, buffer, used, take);
            offset += take;
            used += take;
            Drain(nowMs);
        }
    }

    private void Drain(long nowMs)
    {
        // Keep an unfinished candidate, but allow a later CRC-verified frame to
        // resynchronize immediately after a truncated packet or bogus length.
        int partial = -1;
        for (int i = 0; i < used; )
        {
            if (buffer[i] != 0xAA || (i + 1 < used && buffer[i + 1] != 0x06))
            {
                i++;
                continue;
            }
            if (used - i < Header)
            {
                if (partial < 0) partial = i;
                break;
            }
            int size = BitConverter.ToUInt16(buffer, i + 9);
            if (size > MaxPayload)
            {
                if (partial < 0) FormatErrors++;
                i++;
                continue;
            }
            int end = i + Header + size;
            if (end + 2 > used)
            {
                if (partial < 0) partial = i;
                i++;
                continue;
            }
            if (Crc16(i, end) != BitConverter.ToUInt16(buffer, end))
            {
                if (partial < 0) CrcErrors++;
                i++;
                continue;
            }
            if (partial >= 0) FormatErrors++;
            partial = -1;
            if (ValidMessages(i + Header, end))
            {
                Frames++;
                LastFrameMs = nowMs;
                long uid = BitConverter.ToInt64(buffer, i + 3) & 0xFFFFFFFFFFFFL;
                for (int p = i + Header; p < end; p += 2 + buffer[p + 1])
                    Accept(buffer[p], p + 2, uid, nowMs);
            }
            else FormatErrors++;
            i = end + 2;
        }
        used = partial < 0 ? 0 : used - partial;
        if (used > 0) Buffer.BlockCopy(buffer, partial, buffer, 0, used);
    }

    private int Crc16(int start, int end)
    {
        int crc = 0xFFFF;
        for (int i = start; i < end; i++)
        {
            crc ^= buffer[i];
            for (int bit = 0; bit < 8; bit++)
                crc = (crc >> 1) ^ ((crc & 1) == 0 ? 0 : 0xA001);
        }
        return crc;
    }

    // Validate the entire TLV list before changing even one displayed value.
    private bool ValidMessages(int p, int end)
    {
        while (p < end)
        {
            if (end - p < 2) return false;
            int id = buffer[p++], size = buffer[p++];
            if (size > end - p || (id == Position && size != 38) ||
                (id == Spherical && size != 20) ||
                (id == Ranging && size != 13 && size != 17)) return false;
            int fields = id == Ranging ? 1 : (id == Position || id == Spherical ? 3 : 0);
            for (int j = 0; j < fields; j++)
            {
                float value = BitConverter.ToSingle(buffer, p + 8 + 4 * j);
                if (float.IsNaN(value) || float.IsInfinity(value)) return false;
            }
            p += size;
        }
        return true;
    }

    private void Accept(int id, int p, long uid, long nowMs)
    {
        if (id != Position && id != Spherical && id != Ranging) return;
        int cnt = buffer[p + 7];
        long us = BitConverter.ToInt64(buffer, p) & 0xFFFFFFFFFFFFFFL;
        Sample[] group = id == Position ? positions : (id == Spherical ? angles : ranges);
        Sample old = group[cnt];
        if (old != null && old.Uid == uid && (us == old.DeviceUs ||
            (us < old.DeviceUs && nowMs - old.ArrivalMs <= MaxArrivalSkewMs))) return;

        Sample sample = new Sample { Uid = uid, DeviceUs = us, ArrivalMs = nowMs,
                                     A = BitConverter.ToSingle(buffer, p + 8) };
        group[cnt] = sample;
        if (id == Ranging)
        {
            Range = sample.A;
            LastRangeMs = nowMs;
            return;
        }
        sample.B = BitConverter.ToSingle(buffer, p + 12);
        sample.C = BitConverter.ToSingle(buffer, p + 16);
        if (id == Position)
        {
            RawX = sample.A;
            RawY = sample.B;
            RawZ = sample.C;
            LastPositionMs = nowMs;
        }
        else
        {
            RawDistance = sample.A;
            RawAzimuth = sample.B;
            RawElevation = sample.C;
            LastAngleMs = nowMs;
        }

        Sample pos = positions[cnt], angle = angles[cnt];
        if (pos == null || angle == null || pos.Paired || angle.Paired || pos.Uid != angle.Uid ||
            Math.Abs(pos.DeviceUs - angle.DeviceUs) > MaxDeviceSkewUs ||
            Math.Abs(pos.ArrivalMs - angle.ArrivalMs) > MaxArrivalSkewMs) return;
        pos.Paired = angle.Paired = true;
        X = pos.A;
        Y = pos.B;
        Z = pos.C;
        Distance = angle.A;
        Azimuth = angle.B;
        Elevation = angle.C;
        PairCountId = cnt;
        LastPairMs = nowMs;
        Pairs++;
    }
}
