using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Numerics;
using System.Windows.Forms;

public sealed class BenchFrame
{
    public readonly float Roll, Pitch, Yaw;
    public AirReading Ias, Msl, PressureAltitude, Agl;
    public GpsFix Gps;
    public bool CompassMode { get; private set; }
    public Vector3? MagneticField { get; private set; }
    public int MagneticAge { get; private set; }
    public int MagneticQuality { get; private set; }
    public int RotationAge { get; private set; }
    public int RotationQuality { get; private set; }
    public long TimeUs, PoseUs, AccelUs;
    public string Session;
    public long RangeUs;
    public float SlantRangeFt;
    public Vector3 Beam;
    public Quaternion? GamePose, MagneticPose;
    public int GameQuality { get; private set; }
    public MotionReport Gyro, Linear, Gravity;

    // SH-2 uses east/north/up and sensor +X/-Y/-Z as forward/right/down.
    private static Quaternion AircraftPose(Quaternion sensor)
    {
        float half = (float)Math.Sqrt(.5);
        return Quaternion.Normalize(new Quaternion(half, half, 0, 0) * sensor * new Quaternion(1, 0, 0, 0));
    }

    public static BenchFrame Angles(Quaternion pose)
    {
        Vector3 nose = Vector3.Transform(Vector3.UnitX, pose);
        Vector3 wing = Vector3.Transform(Vector3.UnitY, pose);
        Vector3 down = Vector3.Transform(Vector3.UnitZ, pose);
        const double deg = 180 / Math.PI;
        double horizontal = Math.Sqrt(nose.X * nose.X + nose.Y * nose.Y);
        return new BenchFrame(horizontal < 1e-6 ? 0 : (float)(Math.Atan2(wing.Z, down.Z) * deg),
            (float)(Math.Atan2(-nose.Z, horizontal) * deg),
            (float)((horizontal < 1e-6 ? Math.Atan2(-wing.X, wing.Y) : Math.Atan2(nose.Y, nose.X)) * deg));
    }

    private static BenchFrame ParseMotion(string line)
    {
        string[] groups = line.Split('|');
        long time;
        if (groups.Length < 9 || !long.TryParse(groups[1], NumberStyles.None,
            CultureInfo.InvariantCulture, out time) || time <= 0) return null;
        MotionReport game = MotionReport.Parse(groups[2], true, 1);
        if (game == null || game.AgeUs >= time) return null;
        Quaternion pose = AircraftPose(game.Rotation);
        BenchFrame f = Angles(pose);
        f.GamePose = pose;
        f.GameQuality = game.Quality;
        f.CompassMode = true;
        f.TimeUs = time;
        f.PoseUs = time - game.AgeUs;
        MotionReport absolute = MotionReport.Parse(groups[3], true, 1);
        if (absolute != null)
        {
            f.MagneticPose = AircraftPose(absolute.Rotation);
            f.RotationQuality = absolute.Quality;
            f.RotationAge = absolute.AgeUs / 1000;
        }
        else f.RotationAge = f.RotationQuality = -1;
        MotionReport field = MotionReport.Parse(groups[4], false, 2000);
        if (field != null)
        {
            f.MagneticField = field.Value;
            f.MagneticAge = field.AgeUs / 1000;
            f.MagneticQuality = field.Quality;
        }
        else f.MagneticAge = f.MagneticQuality = -1;
        MotionReport accel = MotionReport.Parse(groups[5], false, 320);
        if (accel != null) { f.Acceleration = accel.Value; f.AccelerationAge = accel.AgeUs / 1000; f.AccelUs = time-accel.AgeUs; }
        f.Gyro = MotionReport.Parse(groups[6], false, 40);
        f.Linear = MotionReport.Parse(groups[7], false, 320);
        f.Gravity = MotionReport.Parse(groups[8], false, 20);
        // Optional tab-separated air/GPS fields preserve the telemetry extension point.
        var extra = new Dictionary<string,string>(StringComparer.Ordinal);
        if (groups.Length > 9) foreach (string token in groups[9].Split('\t'))
        {
            int k = token.IndexOf(':');
            if (k <= 0) continue;
            string key = token.Substring(0,k);
            extra[key] = extra.ContainsKey(key) ? null : token.Substring(k+1);
        }
        f.Ias = AirReading.Parse(extra,"ias","kt",0,400);
        f.Msl = AirReading.Parse(extra,"msl","ft",-2000,40000);
        f.PressureAltitude = AirReading.Parse(extra,"pa","ft",-2000,40000);
        f.Agl = AirReading.Parse(extra,"agl","ft",0,20000);
        f.Gps = GpsFix.Parse(extra);
        extra.TryGetValue("session", out f.Session);
        string stamp, range, bx, by, bz;
        if (extra.TryGetValue("laser_us",out stamp) && extra.TryGetValue("laser_ft",out range) &&
            extra.TryGetValue("beam_x",out bx) && extra.TryGetValue("beam_y",out by) && extra.TryGetValue("beam_z",out bz) &&
            Number(range,0,20000,out f.SlantRangeFt) && Number(bx,-1,1,out f.Beam.X) &&
            Number(by,-1,1,out f.Beam.Y) && Number(bz,-1,1,out f.Beam.Z))
            long.TryParse(stamp, NumberStyles.None, CultureInfo.InvariantCulture, out f.RangeUs);
        return f;
    }

    private static int Unsigned(Dictionary<string, string> extra, string name, int maximum)
    {
        string text;
        int n;
        return extra.TryGetValue(name, out text) && int.TryParse(text, NumberStyles.None,
            CultureInfo.InvariantCulture, out n) && n <= maximum ? n : -1;
    }

    public bool HasFreshField(long age)
    {
        return MagneticField.HasValue && age >= 0 && MagneticAge >= 0 && age < 500 - MagneticAge;
    }
    public Vector3? Acceleration { get; private set; }
    public int AccelerationAge { get; private set; }

    internal BenchFrame(float roll, float pitch, float yaw)
    {
        Roll = roll;
        Pitch = pitch;
        Yaw = yaw;
    }

    internal static bool Number(string text, float min, float max, out float value)
    {
        return float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value)
            && value >= min && value <= max;
    }

    private static bool ReadAngle(string field, string prefix, float limit, out float value)
    {
        value = 0;
        return field.StartsWith(prefix, StringComparison.Ordinal)
            && Number(field.Substring(prefix.Length), -limit, limit, out value);
    }

    public static BenchFrame Parse(string line)
    {
        if (line.StartsWith("I2|", StringComparison.Ordinal)) return ParseMotion(line);
        string[] fields = line.Split('\t');
        float roll, pitch, yaw;
        if (fields.Length < 3 || !ReadAngle(fields[0], "roll_deg:", 180, out roll)
            || !ReadAngle(fields[1], "pitch_deg:", 90, out pitch)
            || !ReadAngle(fields[2], "yaw_deg:", 180, out yaw))
            return null;
        BenchFrame sample = new BenchFrame(roll, pitch, yaw);
        if (fields.Length > 3)
        {
            var extra = new Dictionary<string, string>(StringComparer.Ordinal);
            for (int i = 3; i < fields.Length; i++)
            {
                int split = fields[i].IndexOf(':');
                if (split <= 0) continue;
                string key = fields[i].Substring(0, split);
                extra[key] = extra.ContainsKey(key) ? null : fields[i].Substring(split + 1);
            }
            sample.Ias = AirReading.Parse(extra, "ias", "kt", 0, 400);
            sample.Msl = AirReading.Parse(extra, "msl", "ft", -2000, 40000);
            sample.PressureAltitude = AirReading.Parse(extra, "pa", "ft", -2000, 40000);
            sample.Agl = AirReading.Parse(extra, "agl", "ft", 0, 20000);
            sample.Gps = GpsFix.Parse(extra);
            Vector3 accel = Vector3.Zero;
            string x, y, z, age;
            string mode;
            sample.CompassMode = extra.TryGetValue("imu_mode", out mode) && mode == "spi";
            if (sample.CompassMode)
            {
                Vector3 field = Vector3.Zero;
                sample.RotationAge = Unsigned(extra, "rv_age_ms", 60000);
                sample.RotationQuality = Unsigned(extra, "rv_quality", 3);
                sample.MagneticAge = Unsigned(extra, "mag_age_ms", 60000);
                sample.MagneticQuality = Unsigned(extra, "mag_quality", 3);
                if (extra.TryGetValue("mx_ut", out x) && Number(x, -2000, 2000, out field.X)
                    && extra.TryGetValue("my_ut", out y) && Number(y, -2000, 2000, out field.Y)
                    && extra.TryGetValue("mz_ut", out z) && Number(z, -2000, 2000, out field.Z))
                    sample.MagneticField = field;
            }
            int ms;
            if (extra.TryGetValue("ax_ms2", out x) && Number(x, -320, 320, out accel.X)
                && extra.TryGetValue("ay_ms2", out y) && Number(y, -320, 320, out accel.Y)
                && extra.TryGetValue("az_ms2", out z) && Number(z, -320, 320, out accel.Z)
                && extra.TryGetValue("acc_age_ms", out age)
                && int.TryParse(age, NumberStyles.None, CultureInfo.InvariantCulture, out ms) && ms < 500)
            {
                sample.Acceleration = accel;
                sample.AccelerationAge = ms;
            }
        }
        return sample;
    }
}

public sealed class MotionReport
{
    public int AgeUs, Quality;
    public Vector3 Value;
    public Quaternion Rotation;
    public bool Fresh(long elapsedMs) { return elapsedMs >= 0 && elapsedMs < (200000 - AgeUs) / 1000.0; }
    internal static MotionReport Parse(string group, bool quaternion, float limit)
    {
        string[] p = group.Split(',');
        int age, quality;
        Vector3 v = Vector3.Zero;
        if (p.Length != (quaternion ? 6 : 5) ||
            !int.TryParse(p[0], NumberStyles.None, CultureInfo.InvariantCulture, out age) || age >= 200000 ||
            !int.TryParse(p[1], NumberStyles.None, CultureInfo.InvariantCulture, out quality) || quality > 3 ||
            !BenchFrame.Number(p[2], -limit, limit, out v.X) || !BenchFrame.Number(p[3], -limit, limit, out v.Y) ||
            !BenchFrame.Number(p[4], -limit, limit, out v.Z)) return null;
        var report = new MotionReport { AgeUs = age, Quality = quality, Value = v };
        if (quaternion)
        {
            float w;
            if (!BenchFrame.Number(p[5], -1, 1, out w)) return null;
            Quaternion q = new Quaternion(v, w);
            if (Math.Abs(q.LengthSquared() - 1) > .02f) return null;
            report.Rotation = Quaternion.Normalize(q);
        }
        return report;
    }
}

// All timestamps are ESP32 receipt times in microseconds within one IMU session.
public sealed class PoseHistory
{
    private readonly List<BenchFrame> samples = new List<BenchFrame>();
    private BenchFrame pendingRange;
    public void Clear() { samples.Clear(); pendingRange = null; }
    public void Add(BenchFrame f)
    {
        if (!f.GamePose.HasValue) { Clear(); return; }
        if (samples.Count > 0 && f.Session != samples[samples.Count-1].Session) Clear();
        if (samples.Count > 0)
        {
            long delta = f.PoseUs - samples[samples.Count - 1].PoseUs;
            if (delta == 0) return;
            if (delta < 0 || delta > 150000) Clear();
        }
        samples.Add(f);
        while (samples.Count > 1 && f.PoseUs - samples[0].PoseUs > 2000000) samples.RemoveAt(0);
    }
    public void PairRange(BenchFrame f)
    {
        if (f.Agl != null && AirReading.Status(f.Agl,0) != "Not configured") { pendingRange = null; return; }
        if (f.RangeUs > 0 && f.RangeUs <= f.TimeUs) pendingRange = f;
        BenchFrame range = pendingRange;
        if (range == null) return;
        if (f.TimeUs-range.RangeUs >= 750000) { pendingRange = null; return; }
        float? vertical = VerticalRange(range.RangeUs, range.SlantRangeFt, range.Beam);
        if (vertical.HasValue) f.Agl = AirReading.Laser(vertical.Value,(int)((f.TimeUs-range.RangeUs)/1000));
    }
    public Quaternion? At(long us)
    {
        for (int i = samples.Count - 1; i >= 0; i--)
        {
            BenchFrame a = samples[i];
            if (us == a.PoseUs) return a.GamePose;
            if (us < a.PoseUs) continue;
            if (i + 1 == samples.Count) return null;
            BenchFrame b = samples[i + 1];
            return Quaternion.Slerp(a.GamePose.Value, b.GamePose.Value, (float)(us-a.PoseUs)/(b.PoseUs-a.PoseUs));
        }
        return null;
    }
    // Beam is a unit vector in the untrimmed sensor FRD frame (+X,-Y,-Z in native axes).
    public float? VerticalRange(long us, float range, Vector3 beam)
    {
        Quaternion? q = At(us);
        if (!q.HasValue || !(range >= 0 && range <= float.MaxValue) || !(Math.Abs(beam.LengthSquared()-1) < .001)) return null;
        float down = Vector3.Transform(beam,q.Value).Z;
        return down > 0 ? (float?)(range * down) : null;
    }
}

public sealed class AirReading
{
    internal static AirReading Simulated(double number, double? trend = null)
    {
        return new AirReading { state = "Live", value = (float)number, TrendFpm = (float?)trend };
    }
    internal static AirReading Laser(float ft, int age)
    {
        return new AirReading { value = ft, sourceAge = age, state = "Live", Sensor = "ERDI LR1200E2" };
    }
    private float value;
    private int sourceAge;
    internal int SourceAgeMs { get { return sourceAge; } }
    public string Sensor { get; private set; }
    public float? TrendFpm { get; private set; }
    private string state;

    public static string Status(AirReading reading, long age)
    {
        if (reading == null) return "No feed";
        if (reading.state != "Live") return reading.state;
        return Fresh(reading, age).HasValue ? "Live" : "Stale";
    }

    public static float? Fresh(AirReading reading, long frameAge)
    {
        return reading != null && reading.state == "Live" && frameAge >= 0 && frameAge < 750 - reading.sourceAge
            ? (float?)reading.value : null;
    }

    internal static AirReading Parse(Dictionary<string, string> fields, string channel, string unit, float min, float max)
    {
        string value = null, age = null, status = null, sensor = null;
        string prefix = channel + "_";
        fields.TryGetValue(prefix + unit, out value);
        fields.TryGetValue(prefix + "age_ms", out age);
        fields.TryGetValue(prefix + "state", out status);
        fields.TryGetValue(prefix + "sensor", out sensor);
        if (sensor != null && !System.Text.RegularExpressions.Regex.IsMatch(sensor, @"\A[A-Za-z0-9-]{1,14}\z")) sensor = null;
        if (value == null && age == null && status == null && sensor == null) return null;
        AirReading result = new AirReading { Sensor = sensor };
        string trend;
        float rate;
        if ((channel == "pa" || channel == "msl" || channel == "agl") && fields.TryGetValue(
            channel == "agl" ? "agl_closure_fpm" : channel + "_vs_fpm", out trend)
            && BenchFrame.Number(trend, -20000, 20000, out rate)) result.TrendFpm = rate;
        switch (status)
        {
            case "ok":
                bool valid = BenchFrame.Number(value, min, max, out result.value)
                    && int.TryParse(age, NumberStyles.None, CultureInfo.InvariantCulture, out result.sourceAge);
                result.state = valid ? "Live" : "Invalid"; break;
            case "missing": result.state = "Disconnected"; break;
            case "off": result.state = "Not configured"; break;
            case "no_return": result.state = "No return"; break;
            case "no_qnh": result.state = "Set QNH"; break;
            case "fault": result.state = "Fault"; break;
            case "stale": result.state = "Stale"; break;
            default: result.state = "Unknown"; break;
        }
        return result;
    }
}

public sealed class GpsFix
{
    internal static GpsFix Simulated(double latitude, double longitude, double speedKt, double track)
    {
        return new GpsFix { state = "Fix", Latitude = latitude, Longitude = longitude, Speed = (float)speedKt, Track = (float)track };
    }
    public double Latitude, Longitude;
    public float? Track, Speed;
    public string Sensor { get; private set; }
    private string state;
    private int sourceAge;

    internal static bool Coordinate(string text, int limit, out double value)
    {
        return double.TryParse(text, NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint,
            CultureInfo.InvariantCulture, out value) && Math.Abs(value) <= limit;
    }

    internal static GpsFix Parse(Dictionary<string, string> fields)
    {
        string status, lat, lon, age, text;
        if (!fields.TryGetValue("gps_state", out status)) return null;
        GpsFix fix = new GpsFix();
        if (fields.TryGetValue("gps_sensor", out text) && text != null &&
            System.Text.RegularExpressions.Regex.IsMatch(text, @"\A[A-Za-z0-9 -]{1,18}\z"))
            fix.Sensor = text;
        switch (status)
        {
            case "ok":
                fix.state = fields.TryGetValue("gps_lat", out lat) && Coordinate(lat, 90, out fix.Latitude)
                    && fields.TryGetValue("gps_lon", out lon) && Coordinate(lon, 180, out fix.Longitude)
                    && fields.TryGetValue("gps_age_ms", out age)
                    && int.TryParse(age, NumberStyles.None, CultureInfo.InvariantCulture, out fix.sourceAge)
                    ? "Fix" : "Invalid";
                float n;
                if (fields.TryGetValue("gps_gs_kt", out text) && BenchFrame.Number(text, 0, 1000, out n)) fix.Speed = n;
                if (fields.TryGetValue("gps_trk_deg", out text) && BenchFrame.Number(text, 0, 360, out n)) fix.Track = n % 360;
                break;
            case "off": fix.state = "Not configured"; break;
            case "missing": fix.state = "Disconnected"; break;
            case "no_fix": fix.state = "No fix"; break;
            case "stale": fix.state = "Stale"; break;
            case "fault": fix.state = "Fault"; break;
            default: fix.state = "Invalid"; break;
        }
        return fix;
    }

    public static string Status(GpsFix fix, long age)
    {
        if (fix == null) return "No feed";
        if (fix.state != "Fix") return fix.state;
        return age >= 0 && age < 2000 - fix.sourceAge ? "Fix" : "Stale";
    }
}

public sealed class AircraftProfile
{
    public static readonly AircraftProfile DA40NG = new AircraftProfile();
    public readonly string Name = "DA40 NG";
    // Diamond AFM 6.01.15-E, sections 1.5, 2.2-2.3 and 5.3.5 (clean, 1200 kg).
    public readonly double MassKg = 1200, WingArea = 13.244, StallCas = 61, StallIas = 64;
    public readonly int WhiteStart = 60, WhiteEnd = 98, GreenStart = 66, Vno = 130, Vne = 172;
    private AircraftProfile() {}
}

public enum PreviewAlert { None, ApproachingStall, Stall, CautionSpeed, Overspeed, GroundContact }

internal sealed class SpeedEnvelope
{
    public bool Caution, Overspeed;
    public void Update(double? ias, AircraftProfile profile)
    {
        Caution = ias > (Caution ? profile.Vno-2 : profile.Vno);
        Overspeed = ias >= (Overspeed ? profile.Vne-2 : profile.Vne);
    }
}

public sealed class FlightPreview
{
    private const double Rad = Math.PI/180, Knot = 1852.0/3600, Foot = .3048;
    private const double TrimSpeed = 100*Knot, TerrainFeet = 2800;
    private const double Gravity = 9.80665, SeaDensity = 1.225, CriticalAngle = 15*Rad;
    private const double ParasiteDrag = .034, InducedDrag = .042;
    private readonly double peakLift, trimIncidence, trimPower;
    private double forward, vertical, height;
    private bool approaching, stalled, grounded;
    private readonly SpeedEnvelope limits = new SpeedEnvelope();
    public AircraftProfile Profile { get; private set; }
    public PreviewAlert Alert { get; private set; }
    private double? yawOffset;
    private long previousMs;
    public double East { get; private set; }
    public double North { get; private set; }
    public double Track { get; private set; }
    public double CameraHeight { get { return Math.Max(1.8,height); } }
    public BenchFrame Air { get; private set; }

    public FlightPreview(long now) : this(now,AircraftProfile.DA40NG,650) {}

    public FlightPreview(long now, AircraftProfile profile, double startAglFt)
    {
        Profile = profile;
        height = startAglFt*Foot;
        previousMs = now;
        double weight = profile.MassKg*Gravity;
        double qsTrim = .5*SeaDensity*TrimSpeed*TrimSpeed*profile.WingArea;
        double vs = profile.StallCas*Knot;
        peakLift = weight/(.5*SeaDensity*vs*vs*profile.WingArea);
        double trimLift = weight/qsTrim;
        trimIncidence = CriticalAngle*trimLift/peakLift;
        forward = TrimSpeed/Math.Sqrt(Density()/SeaDensity);
        trimPower = qsTrim*(ParasiteDrag+InducedDrag*trimLift*trimLift)*forward;
        Air = new BenchFrame(0,0,0);
        Publish();
    }

    private double Density()
    {
        return SeaDensity*Math.Pow(Math.Max(.3,1-6.87535e-6*(TerrainFeet+height/Foot)),4.2561);
    }

    public void Update(long now, BenchFrame pose, float? magneticHeading = null)
    {
        double dt = (now-previousMs)/1000.0;
        previousMs = now;
        if (pose != null)
        {
            // Set the simulated map orientation once, so compass reacquisition cannot teleport the view.
            if (!yawOffset.HasValue) yawOffset = magneticHeading.HasValue ? magneticHeading.Value-pose.Yaw : 0;
            Track = (pose.Yaw+yawOffset.Value+720)%360;
        }
        // Resume from the current position after a suspended UI or sleeping computer.
        if (dt <= 0 || dt > 1) return;
        double pitch = pose == null ? 0 : pose.Pitch*Rad;
        double bank = pose == null ? 0 : pose.Roll*Rad;
        int steps = (int)Math.Ceiling(dt/.02);
        for (int i=0; i<steps && !grounded; i++) Advance(dt/steps,pitch,bank);
        Publish();
    }

    private void Advance(double dt, double pitch, double bank)
    {
        // Integrate the velocity vector; the board sets body attitude, not flight-path angle.
        double speed = Math.Sqrt(forward*forward+vertical*vertical);
        double gamma = Math.Atan2(vertical,forward);
        double alpha = Math.IEEERemainder(pitch+trimIncidence-gamma,2*Math.PI);
        double magnitude = Math.Abs(alpha);
        approaching = magnitude >= CriticalAngle*(approaching ? .74 : .82);
        stalled = magnitude >= CriticalAngle*(stalled ? .87 : 1);
        double cl = Math.Max(-1,Math.Min(1,alpha/CriticalAngle))*peakLift;
        double separation = Math.Max(0,Math.Min(1,(magnitude-CriticalAngle)/(14*Rad)));
        separation *= separation*(3-2*separation);
        cl += separation*(Math.Sin(2*alpha)-cl);
        double cd = ParasiteDrag+InducedDrag*cl*cl+separation*(.30+1.55*Math.Pow(Math.Sin(alpha),2));
        double qsPerKg = .5*Density()*speed*speed*Profile.WingArea/Profile.MassKg;
        double lift = qsPerKg*cl*Math.Cos(bank), drag = qsPerKg*cd;
        // Constant propulsive power chosen for level 100 KIAS trim; finite static thrust.
        double thrust = trimPower/(Profile.MassKg*Math.Max(24,speed));
        double c = Math.Cos(gamma), s = Math.Sin(gamma);
        forward += (thrust*Math.Cos(pitch)-drag*c-lift*s)*dt;
        vertical += (thrust*Math.Sin(pitch)-drag*s+lift*c-Gravity)*dt;
        height += vertical*dt;
        North += forward*Math.Cos(Track*Rad)*dt;
        East += forward*Math.Sin(Track*Rad)*dt;
        if (height <= 0) { height = forward = vertical = 0; grounded = true; }
    }

    private void Publish()
    {
        double cas = Math.Sqrt((forward*forward+vertical*vertical)*Density()/SeaDensity)/Knot;
        // Approximate clean IAS position error between the AFM stall datum and cruise.
        double ias = cas+(Profile.StallIas-Profile.StallCas)*Math.Max(0,Math.Min(cas/Profile.StallCas,
            (100-cas)/(100-Profile.StallCas)));
        limits.Update(ias,Profile);
        Alert = grounded ? PreviewAlert.GroundContact : stalled ? PreviewAlert.Stall :
            limits.Overspeed ? PreviewAlert.Overspeed : approaching ? PreviewAlert.ApproachingStall :
            limits.Caution ? PreviewAlert.CautionSpeed : PreviewAlert.None;
        double vs = vertical*60/Foot;
        Air.Ias = AirReading.Simulated(ias);
        Air.PressureAltitude = AirReading.Simulated(TerrainFeet+height/Foot,vs);
        Air.Agl = AirReading.Simulated(height/Foot,-vs);
        Air.Gps = GpsFix.Simulated(43.6+North/111320, -79.6+East/(111320*Math.Cos(43.6*Rad)),Math.Abs(forward)/Knot,(Track+(forward < 0 ? 180 : 0))%360);
    }
}

// Reactive, downward-clearance cues. Rates are ft/min, positive toward terrain.
public sealed class GroundProximity
{
    private static readonly int[] Levels = {500,200,100,50,40,30,20,10};
    private readonly bool[] armed = new bool[Levels.Length];
    private long lastMs = -1, baseMs, heightUntil;
    private float previous, baseHeight;
    private double? rate;
    private string candidate;
    private long candidateSince;
    public string Alert { get; private set; }
    public string HeightCall { get; private set; }

    public void Clear()
    {
        Array.Clear(armed,0,armed.Length);
        lastMs = -1; rate = null; candidate = Alert = HeightCall = null;
    }

    public void Update(long now, AirReading agl, AirReading baro, long age)
    {
        float? height = AirReading.Fresh(agl,age);
        if (!height.HasValue) { Clear(); return; }
        long stamp = now-age-agl.SourceAgeMs;
        if (now >= heightUntil) HeightCall = null;
        if (stamp == lastMs && lastMs >= 0) return;
        if (lastMs < 0 || stamp < lastMs || stamp-lastMs >= 750)
        {
            Clear(); baseMs = stamp; baseHeight = previous = height.Value;
        }
        float h = height.Value;
        if (stamp-baseMs >= 300)
        {
            double instantaneous = (baseHeight-h)*60000.0/(stamp-baseMs);
            double fraction = 1-Math.Exp(-(stamp-baseMs)/600.0);
            rate = rate.HasValue ? rate+(instantaneous-rate)*fraction : instantaneous;
            baseMs = stamp; baseHeight = h;
        }
        double closure = agl.TrendFpm ?? rate.GetValueOrDefault();
        double seconds = closure > 0 ? 60*h/closure : double.PositiveInfinity;
        bool pull = Alert == "PULL UP", terrain = Alert == "TERRAIN", sink = Alert == "SINK RATE";
        float? vs = AirReading.Fresh(baro,age).HasValue ? baro.TrendFpm : null;
        string next = h <= 1000 && closure >= (pull ? 650 : 800) && seconds <= (pull ? 9 : 6) ? "PULL UP" :
                h <= 1000 && closure >= (terrain ? 650 : 800) && seconds <= (terrain ? 18 : 14) ? "TERRAIN" :
                h <= (sink ? 1100 : 1000) && vs <= (sink ? -1000 : -1200) ? "SINK RATE" : null;
        if (next != candidate) { candidate = next; candidateSince = stamp; }
        if (next == null || stamp-candidateSince >= 250) Alert = next;
        for (int i=0; i<Levels.Length; i++)
        {
            int level = Levels[i];
            if (h >= level+Math.Max(5,level*.05)) armed[i] = true;
            if (armed[i] && previous > level && h <= level)
            {
                armed[i] = false;
                HeightCall = level.ToString(CultureInfo.InvariantCulture);
                heightUntil = now+2000;
            }
        }
        lastMs = stamp; previous = h;
    }
}

public sealed class PanelCallouts
{
    public string Text { get; private set; }
    public bool Warning { get; private set; }

    public void Update(GroundProximity ground, FlightPreview preview, FlightCues live = null)
    {
        var speed = preview == null ? PreviewAlert.None : preview.Alert;
        if (preview == null && live != null)
            speed = live.SpeedLimits.Overspeed ? PreviewAlert.Overspeed : live.SpeedLimits.Caution ? PreviewAlert.CautionSpeed : PreviewAlert.None;
        string text = ground.Alert;
        // Preserve stall annunciation during a simultaneous terrain encounter.
        if (speed == PreviewAlert.GroundContact) text = "GROUND CONTACT";
        else if (speed == PreviewAlert.Stall) text = text == "PULL UP" || text == "TERRAIN" ? "STALL / TERRAIN" : "STALL";
        else if (text == null || (text == "SINK RATE" && speed == PreviewAlert.Overspeed))
        {
            if (speed == PreviewAlert.Overspeed) text = "VNE";
            else if (speed == PreviewAlert.CautionSpeed) text = "CAUTION SPEED";
            else if (speed == PreviewAlert.ApproachingStall) text = "APPROACHING STALL";
        }
        Warning = text == "STALL" || text == "STALL / TERRAIN" || text == "VNE" || text == "PULL UP" || text == "GROUND CONTACT";
        Text = text ?? ground.HeightCall;
    }

    public void Clear() { Text = null; Warning = false; }
}

public sealed class DirectTo
{
    public double Latitude { get; private set; }
    public double Longitude { get; private set; }
    public bool Selected { get; private set; }
    public bool Arrived { get; private set; }
    public double? Distance, Bearing, TrackError;
    public string Mode { get; private set; }
    public void Set(double latitude, double longitude)
    {
        if (!(Math.Abs(latitude) <= 90 && Math.Abs(longitude) <= 180))
            throw new ArgumentOutOfRangeException("coordinates");
        Latitude = latitude;
        Longitude = longitude;
        Selected = true;
        Arrived = false;
        Distance = Bearing = TrackError = null;
        Mode = "WAIT GPS";
    }
    public void Clear() { Selected = Arrived = false; Distance = Bearing = TrackError = null; Mode = "OFF"; }

    public void Update(GpsFix fix, long age, bool inhibit)
    {
        Distance = Bearing = TrackError = null;
        if (!Selected) { Mode = "OFF"; return; }
        if (Arrived) { Mode = "ARRIVED"; return; }
        if (GpsFix.Status(fix, age) != "Fix") { Mode = "WAIT GPS"; return; }
        const double rad = Math.PI / 180;
        double a = fix.Latitude * rad, b = Latitude * rad, d = (Longitude - fix.Longitude) * rad;
        double east = Math.Sin(d) * Math.Cos(b);
        double north = Math.Cos(a) * Math.Sin(b) - Math.Sin(a) * Math.Cos(b) * Math.Cos(d);
        double length = Math.Sqrt(east * east + north * north);
        double dot = Math.Sin(a) * Math.Sin(b) + Math.Cos(a) * Math.Cos(b) * Math.Cos(d);
        Distance = 3440.065 * Math.Atan2(length, dot);
        if (Distance.Value <= 0.1) { Arrived = true; Mode = "ARRIVED"; return; }
        if (length < 1e-10 || Math.Abs(fix.Latitude) == 90) { Mode = "NO COURSE"; return; }
        Bearing = (Math.Atan2(east, north) / rad + 360) % 360;
        if (!fix.Track.HasValue || !(fix.Speed >= 5)) { Mode = "WAIT TRACK"; return; }
        if (inhibit) { Mode = "SUSP"; return; }
        TrackError = (Bearing.Value - fix.Track.Value + 540) % 360 - 180;
        Mode = "DIRECT";
    }
}

public struct ReadoutMeans
{
    public float? Roll, Pitch, Yaw, Load;
}

public sealed class ReadoutHistory
{
    // One Euro filter. Estimate velocity from successive measurements, then open
    // the low-pass bandwidth as motion increases. Only the footer consumes these values.
    private sealed class Axis
    {
        private readonly bool circular;
        private readonly double minHz, beta;
        private long lastUs;
        private double previous, filtered, velocity;
        public float? Digits { get; private set; }

        public Axis(bool circular, double minHz, double beta)
        {
            this.circular = circular;
            this.minHz = minHz;
            this.beta = beta;
        }

        private double Wrap(double value)
        {
            return circular ? Math.IEEERemainder(value,360) : value;
        }

        private static double Blend(double hz, double dt)
        {
            double k = 2*Math.PI*hz*dt;
            return k/(1+k);
        }

        public void Clear() { Digits = null; }

        public void Add(long us, float value, long maxGapUs)
        {
            long elapsed = us-lastUs;
            if (!Digits.HasValue || elapsed >= maxGapUs)
            {
                filtered = value;
                velocity = 0;
                Digits = (float)Math.Round(value,1,MidpointRounding.AwayFromZero);
            }
            else
            {
                if (elapsed <= 0) return;
                double dt = elapsed/1000000.0;
                double rate = Wrap(value-previous)/dt;
                velocity += Blend(2,dt)*(rate-velocity);
                filtered = Wrap(filtered+Blend(minHz+beta*Math.Abs(velocity),dt)*Wrap(value-filtered));
                // A small margin beyond half a displayed tenth stops digit chatter.
                if (Math.Abs(Wrap(filtered-Digits.Value)) >= .065)
                    Digits = (float)Math.Round(filtered,1,MidpointRounding.AwayFromZero);
            }
            lastUs = us;
            previous = value;
        }
    }

    private readonly Axis roll = new Axis(true,.75,.16), pitch = new Axis(false,.75,.16),
        yaw = new Axis(true,.75,.16), loadAxis = new Axis(false,1.3,4);
    private long lastPacketMs, lastAccelMs;

    public void Clear() { roll.Clear(); pitch.Clear(); yaw.Clear(); loadAxis.Clear(); }

    public void Add(long now, BenchFrame pose, float? load, int accelAge, long? poseUs = null, long? accelUs = null)
    {
        if (now-lastPacketMs >= 750 || now < lastPacketMs) Clear();
        long time = poseUs ?? now*1000;
        long gap = poseUs.HasValue ? 200000 : 750000;
        roll.Add(time,pose.Roll,gap);
        pitch.Add(time,pose.Pitch,gap);
        yaw.Add(time,pose.Yaw,gap);
        lastPacketMs = now;
        lastAccelMs = now-accelAge;
        if (load.HasValue && accelAge < 500)
            loadAxis.Add(accelUs ?? lastAccelMs*1000,load.Value,500000);
        else loadAxis.Clear();
    }

    public ReadoutMeans At(long now)
    {
        if (now-lastPacketMs >= 750) return new ReadoutMeans();
        return new ReadoutMeans { Roll = roll.Digits, Pitch = pitch.Digits, Yaw = yaw.Digits,
            Load = now-lastAccelMs < 500 ? loadAxis.Digits : null };
    }
}

public sealed class TurnRateHistory
{
    private struct Sample { public long Us; public float Rate; }
    private readonly LinkedList<Sample> samples = new LinkedList<Sample>();
    private long lastDigitsUs;
    public float? Indication { get; private set; }
    public float? Digits { get; private set; }

    public void Clear()
    {
        samples.Clear();
        Indication = Digits = null;
    }

    public void Add(long us, float? rate)
    {
        if (!rate.HasValue) { Clear(); return; }
        if (samples.Count > 0)
        {
            long gap = us - samples.Last.Value.Us;
            if (gap <= 0) return; // Multiple packets can contain the same gyro report.
            if (gap >= 200000) Clear();
        }
        samples.AddLast(new Sample { Us = us, Rate = rate.Value });
        if (samples.Count < 2) return;
        long cutoff = us - 1000000;
        while (samples.First.Next.Value.Us <= cutoff) samples.RemoveFirst();
        Sample previous = samples.First.Value;
        long start = Math.Max(cutoff,previous.Us);
        double area = 0;
        for (var node = samples.First.Next; node != null; node = node.Next)
        {
            Sample current = node.Value;
            long left = Math.Max(previous.Us,start);
            double fraction = (double)(left-previous.Us)/(current.Us-previous.Us);
            double leftRate = previous.Rate + (current.Rate-previous.Rate)*fraction;
            area += .5*(leftRate+current.Rate)*(current.Us-left);
            previous = current;
        }
        float mean = (float)(area/(us-start));
        float threshold = Indication.GetValueOrDefault() == 0 ? .25f : .15f;
        Indication = Math.Abs(mean) < threshold ? 0 : mean;
        bool refreshDigits = us-lastDigitsUs >= 200000 && Math.Abs(Indication.Value-Digits.GetValueOrDefault()) >= .075f;
        if (!Digits.HasValue || Math.Sign(Digits.Value) != Math.Sign(Indication.Value) || refreshDigits)
        {
            Digits = (float)Math.Round(Indication.Value,1,MidpointRounding.AwayFromZero);
            lastDigitsUs = us;
        }
    }
}

public sealed class FlightCues
{
    public AircraftProfile Profile = AircraftProfile.DA40NG;
    private bool bank, bankLimit, high, low;
    internal readonly SpeedEnvelope SpeedLimits = new SpeedEnvelope();
    public string Warnings { get; private set; }
    public string Cautions { get; private set; }
    // Screen conventions: clockwise bank is positive, downward pitch cue points toward a lower horizon.
    public int WingsLevelDirection { get; private set; }
    public int HorizonDirection { get; private set; }
    public bool BankWarning { get { return bankLimit; } }
    public void Update(BenchFrame pose, bool aligned, float? ias)
    {
        float b = aligned && pose != null ? Math.Abs(pose.Roll) : 0;
        float p = aligned && pose != null ? pose.Pitch : 0;
        // Entry thresholds use the AFM and generic upset-training references in the project notes.
        // Separate release thresholds keep the label steady near a boundary.
        bank = b > (bank ? 42 : 45);
        bankLimit = b > (bankLimit ? 58 : 60);
        high = p > (high ? 23 : 25);
        low = p < (low ? -8 : -10);
        SpeedLimits.Update(ias,Profile);
        WingsLevelDirection = bank && b < 179 && Math.Abs(p) < 85 ? -Math.Sign(pose.Roll) : 0;
        HorizonDirection = high ? 1 : low ? -1 : 0;
        var warnings = new List<string>(2);
        var cautions = new List<string>(3);
        if (bankLimit) warnings.Add("BANK LIMIT"); else if (bank) cautions.Add("BANK ANGLE");
        if (high) cautions.Add("PITCH HIGH"); else if (low) cautions.Add("PITCH LOW");
        if (SpeedLimits.Overspeed) warnings.Add("VNE"); else if (SpeedLimits.Caution) cautions.Add("CAUTION SPEED");
        Warnings = String.Join("  /  ", warnings.ToArray());
        Cautions = String.Join("  /  ", cautions.ToArray());
    }
}

public sealed class AttitudeReference
{
    private const double Rad = Math.PI / 180;
    private Quaternion mountCorrection = Quaternion.Identity;
    private Quaternion frontAxes = Quaternion.Identity;
    private float frontYaw;
    private long goodSinceUs = -1, anchorUs = -1, lastPacketUs = -1;
    private string headingSession;
    private float magneticOffset;
    private bool anchorHasYaw;
    private float trimRoll, trimPitch;
    private int frontIndex = -1;
    private bool hasLevel, acquireYaw;
    private Vector3? normal;
    public bool NormalSet { get { return normal.HasValue; } }
    public float? LoadG(BenchFrame f, long age)
    {
        if (f == null || !f.Acceleration.HasValue || age < 0 || age >= 500 - f.AccelerationAge) return null;
        return Vector3.Dot(f.Acceleration.Value, normal ?? Vector3.UnitZ) / 9.80665f;
    }
    public bool Aligned { get { return hasLevel && frontIndex >= 0; } }
    private Vector3 BodyVector(Vector3 sensor)
    {
        return Vector3.Transform(new Vector3(sensor.X, -sensor.Y, -sensor.Z),
            Quaternion.Conjugate(mountCorrection * frontAxes));
    }
    public float? SlipG(BenchFrame f, long age)
    {
        if (!Aligned || Step != FrontStep.Idle || f == null || !f.Acceleration.HasValue ||
            age < 0 || age >= 200 - f.AccelerationAge) return null;
        return -BodyVector(f.Acceleration.Value).Y / 9.80665f;
    }
    public float? TurnRate(BenchFrame f, long age)
    {
        if (!Aligned || Step != FrontStep.Idle || f == null || !f.GamePose.HasValue ||
            f.Gyro == null || !f.Gyro.Fresh(age) || age < 0 || age*1000 + f.TimeUs-f.PoseUs >= 200000) return null;
        Quaternion body = f.GamePose.Value * mountCorrection * frontAxes;
        Vector3 nose = Vector3.Transform(Vector3.UnitX,body);
        Vector3 omega = Vector3.Transform(BodyVector(f.Gyro.Value),body);
        Vector3 velocity = Vector3.Cross(omega,nose);
        float horizontal = nose.X*nose.X + nose.Y*nose.Y;
        if (horizontal < .03f) return null;
        return (float)((nose.X*velocity.Y - nose.Y*velocity.X) / horizontal / Rad);
    }
    public float? RollRate(BenchFrame f, long age)
    {
        return Aligned && Step == FrontStep.Idle && f != null && f.Gyro != null && f.Gyro.Fresh(age)
            ? (float?)(BodyVector(f.Gyro.Value).X / Rad) : null;
    }
    public float? MagneticHeading(BenchFrame f, long age, out string state)
    {
        return MagneticBearing(f,age,2,out state);
    }

    private float? MagneticBearing(BenchFrame f, long age, int minQuality, out string state)
    {
        if (f == null || !f.CompassMode) { state = "No compass feed"; return null; }
        if (!f.HasFreshField(age) || f.RotationAge < 0 || age >= 500 - f.RotationAge ||
            (f.GamePose.HasValue && !f.MagneticPose.HasValue))
        { state = "Waiting for sensor"; return null; }
        if (f.MagneticQuality < minQuality || f.RotationQuality < minQuality) { state = "Calibrate compass"; return null; }
        if (!Aligned || Step != FrontStep.Idle) { state = "Set Level and Front"; return null; }
        // Absolute magnetic yaw from SH-2. Front and mount trim apply; the relative yaw zero never does.
        Quaternion yaw = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, (float)(f.Yaw * Rad));
        Vector3 nose = Vector3.Transform(Vector3.UnitX, (f.MagneticPose ?? (yaw * Tilt(f))) * mountCorrection * frontAxes);
        if (nose.X * nose.X + nose.Y * nose.Y < .001f) { state = "Nose vertical"; return null; }
        state = "MAG";
        return (float)((Math.Atan2(nose.Y, nose.X) / Rad + 360) % 360);
    }

    // Called on display refresh. Only incoming observations may establish or renew the reference.
    public float? RibbonHeading(BenchFrame f, long age, out string state, out int coastSeconds)
    {
        coastSeconds = 0;
        state = "Waiting for sensor";
        if (f == null || age < 0 || age >= 750 ||
            (f.GamePose.HasValue && age*1000+f.TimeUs-f.PoseUs >= 200000)) return null;
        if (!Aligned || Step != FrontStep.Idle) { state = "Set Level and Front"; return null; }
        BenchFrame body = Apply(f);
        if (Math.Abs(body.Pitch) >= 88.2f) { state = "Nose vertical"; return null; }
        float? bearing = MagneticBearing(f,age,1,out state);
        if (state == "Nose vertical") return null;
        bool tracked = f.GamePose.HasValue && f.TimeUs == lastPacketUs && f.Session == headingSession;
        if (bearing.HasValue && f.MagneticQuality >= 2 && f.RotationQuality >= 2 &&
            (!f.GamePose.HasValue || (tracked && goodSinceUs >= 0 && anchorUs-goodSinceUs >= 800000)))
            return bearing;
        long elapsedUs = f.TimeUs-anchorUs+age*1000;
        if (tracked && anchorHasYaw && anchorUs >= 0 && elapsedUs >= 0 && elapsedUs < 10000000)
        {
            coastSeconds = (int)(elapsedUs/1000000);
            state = "GYRO";
            return (body.Yaw+magneticOffset+720)%360;
        }
        if (bearing.HasValue) { state = "MAG EST"; return bearing; }
        if (f.GamePose.HasValue && f.GameQuality == 0) { state = "Waiting for sensor"; return null; }
        // Legacy SPI Euler angles come from the magnetic pose itself. Only I2 and
        // UART-RVC supply an independent relative orientation for this fallback.
        if (f.CompassMode && !f.GamePose.HasValue) return null;
        state = "REL";
        return body.Yaw;
    }
    public enum FrontStep { Idle, Raise, Lower }
    public FrontStep Step { get; private set; }
    public float Lift { get; private set; }
    public bool Diagonal { get; private set; }
    private Vector2 startElevation;
    private int candidate;

    private static Quaternion Tilt(BenchFrame f)
    {
        return Quaternion.CreateFromAxisAngle(Vector3.UnitY, (float)(f.Pitch * Rad))
             * Quaternion.CreateFromAxisAngle(Vector3.UnitX, (float)(f.Roll * Rad));
    }

    public void SetLevel(BenchFrame f) { SetLevel(f, 0); }

    public void SetLevel(BenchFrame f, long frameAge)
    {
        CancelFront();
        mountCorrection = Quaternion.Conjugate(Tilt(f));
        trimRoll = f.Roll;
        trimPitch = f.Pitch;
        hasLevel = true;
        normal = null;
        if (f.Acceleration.HasValue && frameAge >= 0 && frameAge < 500 - f.AccelerationAge)
        {
            float magnitude = f.Acceleration.Value.Length() / 9.80665f;
            if (magnitude >= .9f && magnitude <= 1.1f) normal = Vector3.Normalize(f.Acceleration.Value);
        }
        ZeroYaw(f);
    }

    // Elevation of each unremapped horizontal body axis. World yaw has no
    // effect on either measurement, including when it crosses +/-180 degrees.
    private Vector2 Elevation(BenchFrame f)
    {
        Quaternion pose = Quaternion.Normalize(Tilt(f) * mountCorrection);
        Vector3 gravity = Vector3.Transform(Vector3.UnitZ, Quaternion.Conjugate(pose));
        return new Vector2(ElevationDegrees(-gravity.X), ElevationDegrees(-gravity.Y));
    }

    private static float ElevationDegrees(float z)
    {
        return (float)(Math.Asin(Math.Max(-1, Math.Min(1, z))) / Rad);
    }

    public void BeginFront(BenchFrame f)
    {
        ClearHeading();
        startElevation = Elevation(f);
        Lift = 0;
        Diagonal = false;
        Step = FrontStep.Raise;
    }

    public void CancelFront() { Step = FrontStep.Idle; }

    public bool ObserveFront(BenchFrame f)
    {
        if (Step == FrontStep.Idle) return false;
        Vector2 delta = Elevation(f) - startElevation;
        float x = Math.Abs(delta.X), y = Math.Abs(delta.Y);
        if (Step == FrontStep.Raise)
        {
            Lift = Math.Max(x, y);
            Diagonal = Lift > 5 && Math.Min(x, y) > Lift * 0.55f;
            if (Diagonal || Lift < 15f - 0.0001f) return false;
            // Quarter turns from sensor +X to the edge that rose.
            candidate = x >= y ? (delta.X >= 0 ? 0 : 2) : (delta.Y >= 0 ? 1 : 3);
            Step = FrontStep.Lower;
            return false;
        }

        bool alongX = candidate % 2 == 0;
        Lift = (alongX ? delta.X : delta.Y) * (candidate >= 2 ? -1 : 1);
        Diagonal = (alongX ? y : x) > Math.Max(5, Lift * 0.55f);
        if (Diagonal || Lift > 4) return false;
        SetEdge(candidate);
        ZeroYaw(f);
        CancelFront();
        return true;
    }

    private void SetEdge(int index)
    {
        frontIndex = index;
        frontAxes = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, (float)(Math.Max(0, index) * Math.PI / 2));
    }

    private void ZeroYaw(BenchFrame f)
    {
        ClearHeading();
        frontYaw = 0;
        frontYaw = Apply(f).Yaw;
        acquireYaw = false;
    }

    private void ClearHeading()
    {
        goodSinceUs = anchorUs = lastPacketUs = -1;
        anchorHasYaw = false;
        headingSession = null;
    }

    public void OnSample(BenchFrame f)
    {
        if (acquireYaw) ZeroYaw(f);
        if (!f.GamePose.HasValue) { ClearHeading(); return; }
        if (f.Session != headingSession || f.TimeUs < lastPacketUs || f.TimeUs-lastPacketUs >= 200000)
            ClearHeading();
        lastPacketUs = f.TimeUs;
        headingSession = f.Session;
        if (f.GameQuality == 0) anchorHasYaw = false;
        string state;
        float? mag = MagneticHeading(f,0,out state);
        BenchFrame body = Apply(f);
        if (!mag.HasValue || Math.Abs(body.Pitch) >= 88.2f)
        {
            goodSinceUs = -1;
            return;
        }
        long observationUs = f.TimeUs-1000L*Math.Max(f.RotationAge,f.MagneticAge);
        if (goodSinceUs < 0) goodSinceUs = observationUs;
        if (observationUs-goodSinceUs >= 800000)
        {
            anchorUs = observationUs;
            anchorHasYaw = f.GameQuality > 0;
            magneticOffset = mag.Value-body.Yaw;
        }
    }

    public void LostSignal() { ClearHeading(); CancelFront(); frontYaw = 0; acquireYaw = hasLevel || frontIndex >= 0; }

    public void Clear()
    {
        hasLevel = false;
        normal = null;
        trimRoll = trimPitch = 0;
        SetEdge(-1);
        LostSignal();
        mountCorrection = Quaternion.Identity;
    }

    public void Save(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(path));
        string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            Vector3 n = normal.GetValueOrDefault();
            File.WriteAllText(temp, String.Format(CultureInfo.InvariantCulture, "v2 {0} {1:R} {2:R} {3} {4:R} {5:R} {6:R}",
                hasLevel ? 1 : 0, trimRoll, trimPitch, frontIndex, n.X, n.Y, n.Z));
            if (File.Exists(path)) File.Replace(temp, path, null);
            else File.Move(temp, path);
        }
        finally { if (File.Exists(temp)) File.Delete(temp); }
    }

    public void Load(string path)
    {
        if (!File.Exists(path)) return;
        string[] parts = File.ReadAllText(path).Trim().Split(' ');
        float r, p;
        int edge;
        if (parts.Length != 8 || parts[0] != "v2" || (parts[1] != "1" && parts[1] != "0")
            || !float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out r) || !(Math.Abs(r) <= 180)
            || !float.TryParse(parts[3], NumberStyles.Float, CultureInfo.InvariantCulture, out p) || !(Math.Abs(p) <= 90)
            || !int.TryParse(parts[4], NumberStyles.Integer, CultureInfo.InvariantCulture, out edge) || edge < -1 || edge > 3)
            throw new InvalidDataException("Invalid calibration file");
        Vector3 n = Vector3.Zero;
        if (!float.TryParse(parts[5], NumberStyles.Float, CultureInfo.InvariantCulture, out n.X)
            || !float.TryParse(parts[6], NumberStyles.Float, CultureInfo.InvariantCulture, out n.Y)
            || !float.TryParse(parts[7], NumberStyles.Float, CultureInfo.InvariantCulture, out n.Z)
            || (n != Vector3.Zero && !(Math.Abs(n.Length() - 1) < .001f))) throw new InvalidDataException("Invalid normal axis");
        Clear();
        if (parts[1] == "1") SetLevel(new BenchFrame(r, p, 0));
        if (hasLevel && n != Vector3.Zero) normal = Vector3.Normalize(n);
        SetEdge(edge);
        LostSignal();
    }

    public BenchFrame Apply(BenchFrame f)
    {
        if (f == null) return null;
        if (f.GamePose.HasValue) return ApplyPose(f.GamePose.Value);
        // Apply the mounting correction in body coordinates, then the yaw origin in world coordinates.
        Quaternion yaw = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, (float)((f.Yaw - frontYaw) * Rad));
        Quaternion q = Quaternion.Normalize(yaw * Tilt(f) * mountCorrection * frontAxes);
        Vector3 forward = Vector3.Transform(Vector3.UnitX, q);
        Vector3 right = Vector3.Transform(Vector3.UnitY, q);
        Vector3 down = Vector3.Transform(Vector3.UnitZ, q);
        double horizontal = Math.Sqrt(forward.X * forward.X + forward.Y * forward.Y);
        if (horizontal < 0.000001)
            return new BenchFrame(0, forward.Z < 0 ? 90 : -90, (float)(Math.Atan2(-right.X, right.Y) / Rad));
        return new BenchFrame((float)(Math.Atan2(right.Z, down.Z) / Rad),
            (float)(Math.Atan2(-forward.Z, horizontal) / Rad),
            (float)(Math.Atan2(forward.Y, forward.X) / Rad));
    }
    public BenchFrame ApplyPose(Quaternion q)
    {
        Quaternion origin = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, (float)(-frontYaw * Rad));
        return BenchFrame.Angles(Quaternion.Normalize(origin * q * mountCorrection * frontAxes));
    }
}

internal sealed class CompassSetup : Form
{
    private readonly Func<string,bool> send;
    private readonly Label guide = new Label(), quality = new Label(), data = new Label();
    private readonly Button action = new Button(), record = new Button();
    private StreamWriter log;
    private long loggedUs;
    private string loggedSession;
    private int stage;
    private string pendingId, savedSession, feedback;
    private long deadline;
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private static readonly string[] instructions = {
        "Hold the assembly on 4–6 different faces for about one second each. Work away from speakers and magnets.",
        "Rest the assembly on a stationary surface for at least three seconds.",
        "Rotate about 180° and back on each axis. Continue until both quality readings reach 2/3 or higher.",
        "Unplug USB, wait for the board to power down, then reconnect. Leave this window open to check quality in the new session."
    };
    public CompassSetup(Func<string,bool> sender)
    {
        send = sender;
        Text = "Compass setup and IMU data";
        StartPosition = FormStartPosition.CenterParent;
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = MinimizeBox = false;
        AutoScaleMode = AutoScaleMode.Dpi;
        ClientSize = new Size(452,287);
        BackColor = PanelInstrument.Background;
        ForeColor = Color.WhiteSmoke;
        Font = new Font("Segoe UI",10);
        guide.SetBounds(12,9,427,56); quality.SetBounds(12,71,427,46); data.SetBounds(12,123,427,98);
        action.SetBounds(12,230,195,43); record.SetBounds(218,230,219,43);
        foreach (Button button in new[] { action, record })
        {
            button.FlatStyle = FlatStyle.Flat;
            button.BackColor = Color.FromArgb(28,52,64);
            button.ForeColor = Color.WhiteSmoke;
            button.FlatAppearance.BorderColor = PanelInstrument.Ice;
        }
        record.Text = "Record sensor CSV…";
        Controls.AddRange(new Control[] {guide,quality,data,action,record});
        action.Enabled = false;
        action.Click += delegate {
            if (stage < 2) { stage++; feedback = null; }
            else if (stage == 2 && pendingId == null)
            {
                string id = Guid.NewGuid().ToString("N").Substring(0,8);
                if (send(id)) { pendingId = id; deadline = clock.ElapsedMilliseconds+4000; feedback = "Waiting for sensor acknowledgement"; }
                else feedback = "Save failed. Check USB and retry.";
            }
            action.Enabled = false;
        };
        record.Click += delegate {
            if (log != null) { StopLog(); return; }
            using (var file = new SaveFileDialog { Filter = "CSV files|*.csv", FileName = "imu-bench.csv" })
            {
                if (file.ShowDialog(this) != DialogResult.OK) return;
                try {
                    log = new StreamWriter(file.FileName);
                    log.WriteLine("session,esp_us,pose_us,game_qx,game_qy,game_qz,game_qw,mag_quality,rv_quality,roll_rate_dps,turn_dps,slip_g,linear_x,linear_y,linear_z,gravity_x,gravity_y,gravity_z");
                    record.Text = "Stop recording";
                    loggedUs = -1;
                } catch (Exception ex) { if (!(ex is IOException || ex is UnauthorizedAccessException)) throw; StopLog(); feedback = "Could not open CSV."; }
            }
        };
    }
    private void StopLog()
    {
        if (log != null) {
            try { log.Dispose(); } catch (IOException) { feedback = "CSV write failed."; }
            log = null;
        }
        record.Text = "Record sensor CSV…";
    }
    protected override void Dispose(bool disposing) { if (disposing) StopLog(); base.Dispose(disposing); }
    public void Acknowledge(string line)
    {
        if (pendingId == null) return;
        string[] parts = line.Split(' ');
        if (parts.Length != 3 || parts[1] != pendingId) return;
        pendingId = null;
        if (parts[2] == "OK") { stage = 3; feedback = "Sensor confirmed the flash save."; }
        else feedback = parts[2] == "WAIT" ? "Quality fell. Rotate again before saving." : "Sensor rejected the flash save. Retry.";
    }
    private static string VectorText(MotionReport v,long age)
    {
        return v != null && v.Fresh(age) ? String.Format(CultureInfo.InvariantCulture,"{0:F2}   {1:F2}   {2:F2}",v.Value.X,v.Value.Y,v.Value.Z) : "—";
    }
    public void UpdateSample(BenchFrame f,long age,AttitudeReference reference)
    {
        bool live = f != null && f.GamePose.HasValue && age >= 0 && age*1000+f.TimeUs-f.PoseUs < 200000;
        bool ready = live && f.HasFreshField(age) && f.RotationAge >= 0 && f.RotationAge+age < 200 &&
                     f.MagneticAge+age < 200 && f.MagneticQuality >= 2 && f.RotationQuality >= 2;
        if (pendingId != null && clock.ElapsedMilliseconds > deadline) { pendingId = null; feedback = "Save unconfirmed. Check the connection before retrying."; }
        if (stage == 2 && pendingId == null && live) savedSession = f.Session;
        if (stage == 3 && ready && savedSession != null && f.Session != null && f.Session != savedSession)
            feedback = "New IMU session confirmed. Compass quality recovered.";
        guide.Text = (stage+1) + " / 4    " + instructions[stage];
        action.Text = stage < 2 ? "Next" : stage == 2 ? "Save to sensor" : "Saved to sensor";
        action.Enabled = live && (stage < 2 || stage == 2 && ready && pendingId == null);
        quality.Text = (live ? "MAG  " + (f.MagneticQuality < 0 ? "—" : f.MagneticQuality.ToString()) + "/3     ROTATION  " +
            (f.RotationQuality < 0 ? "—" : f.RotationQuality.ToString()) + "/3" : "Waiting for updated SPI firmware and fresh reports") +
            Environment.NewLine + feedback;
        string magnetic = "Magnetic field    —";
        if (f != null && f.HasFreshField(age))
        {
            Vector3 field = f.MagneticField.Value;
            magnetic = String.Format(CultureInfo.InvariantCulture,
                "Field  {0:F1} µT     X  {1:F1}     Y  {2:F1}     Z  {3:F1}",field.Length(),field.X,field.Y,field.Z);
        }
        if (!live) { data.Text = magnetic; return; }
        float? roll = reference.RollRate(f,age), turn = reference.TurnRate(f,age), slip = reference.SlipG(f,age);
        double? difference = null;
        if (f.MagneticPose.HasValue && f.RotationAge+age < 200) {
            Vector3 a = Vector3.Transform(Vector3.UnitZ, Quaternion.Conjugate(f.GamePose.Value));
            Vector3 b = Vector3.Transform(Vector3.UnitZ, Quaternion.Conjugate(f.MagneticPose.Value));
            difference = Math.Acos(Math.Max(-1,Math.Min(1,Vector3.Dot(a,b))))*180/Math.PI;
        }
        data.Text = String.Format(CultureInfo.InvariantCulture,
            "Horizon  6-axis     Tilt difference  {0}°\r\nBody roll  {1}°/s     Turn  {2}°/s     Gyro  {5}/3\r\nLinear  {3}  m/s²\r\nGravity  {4}  m/s²\r\n{6}",
            difference.HasValue ? difference.Value.ToString("F1") : "—", roll.HasValue ? roll.Value.ToString("F1") : "—",
            turn.HasValue ? turn.Value.ToString("F1") : "—", VectorText(f.Linear,age), VectorText(f.Gravity,age),
            f.Gyro != null && f.Gyro.Fresh(age) ? f.Gyro.Quality.ToString() : "—", magnetic);
        if (log == null || (loggedUs == f.TimeUs && loggedSession == f.Session)) return;
        loggedUs = f.TimeUs; loggedSession = f.Session;
        Quaternion q = f.GamePose.Value;
        string lin = VectorText(f.Linear,age), grav = VectorText(f.Gravity,age);
        try { log.WriteLine(String.Format(CultureInfo.InvariantCulture,"{0},{1},{2},{3:R},{4:R},{5:R},{6:R},{7},{8},{9},{10},{11},{12},{13}",
            f.Session,f.TimeUs,f.PoseUs,q.X,q.Y,q.Z,q.W,f.MagneticQuality,f.RotationQuality,roll,turn,slip,
            lin == "—" ? ",," : lin.Replace("   ",","), grav == "—" ? ",," : grav.Replace("   ",","))); }
        catch (IOException) { StopLog(); feedback = "CSV write failed."; }
    }
}

internal sealed class WaypointEditor : Form
{
    private readonly TextBox[] fields = { new TextBox(), new TextBox() };
    private readonly Label feedback = new Label();
    private int active;
    public double Latitude, Longitude;
    public bool EndRoute;

    private static Button Key(string caption)
    {
        Button key = new Button { Text = caption, Dock = DockStyle.Fill, Margin = new Padding(2),
            FlatStyle = FlatStyle.Flat, BackColor = Color.FromArgb(29, 46, 60), ForeColor = Color.White };
        key.FlatAppearance.BorderColor = Color.FromArgb(65, 86, 99);
        return key;
    }

    public WaypointEditor(DirectTo route, Size panelSize)
    {
        Text = "Direct to waypoint";
        AutoScaleMode = AutoScaleMode.None;
        FormBorderStyle = FormBorderStyle.None;
        StartPosition = FormStartPosition.CenterParent;
        ClientSize = new Size(Math.Min(640, panelSize.Width), Math.Min(380, panelSize.Height));
        BackColor = PanelInstrument.Background;
        ForeColor = Color.White;
        Font = new Font("Segoe UI", 13, GraphicsUnit.Pixel);
        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(7),
            ColumnCount = 2, RowCount = 3 };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 49));
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 51));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 32));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 49));
        Controls.Add(layout);
        var title = new Label { Text = "Direct to waypoint", Dock = DockStyle.Fill,
            Font = new Font(Font.FontFamily, 19, FontStyle.Bold, GraphicsUnit.Pixel) };
        layout.Controls.Add(title, 0, 0);
        var inputs = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 5 };
        layout.Controls.Add(inputs, 0, 1);
        for (int i = 0; i < fields.Length; i++)
        {
            int index = i;
            inputs.RowStyles.Add(new RowStyle(SizeType.Absolute, 19));
            inputs.RowStyles.Add(new RowStyle(SizeType.Absolute, 43));
            string label = i == 0 ? "Latitude   (+N / −S)" : "Longitude   (+E / −W)";
            inputs.Controls.Add(new Label { Text = label, Dock = DockStyle.Fill }, 0, i * 2);
            TextBox field = fields[i];
            field.Dock = DockStyle.Fill;
            field.Multiline = false;
            field.Font = new Font(Font.FontFamily, 23, GraphicsUnit.Pixel);
            field.BackColor = Color.FromArgb(29, 46, 60);
            field.ForeColor = Color.White;
            field.AccessibleName = label;
            field.Enter += delegate { active = index; };
            field.TextChanged += delegate { feedback.Text = ""; };
            inputs.Controls.Add(field, 0, i * 2 + 1);
            if (route.Selected) field.Text = (i == 0 ? route.Latitude : route.Longitude).ToString("0.###############", CultureInfo.InvariantCulture);
        }
        inputs.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        feedback.Text = "Enter signed decimal degrees.";
        feedback.ForeColor = PanelInstrument.Ice;
        feedback.Dock = DockStyle.Fill;
        feedback.AccessibleRole = AccessibleRole.StaticText;
        inputs.Controls.Add(feedback, 0, 4);
        var pad = new TableLayoutPanel { ColumnCount = 4, RowCount = 4, Dock = DockStyle.Fill };
        layout.Controls.Add(pad, 1, 1);
        for (int i = 0; i < 4; i++)
        {
            pad.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 25));
            pad.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
        }
        string[] keys = { "7", "8", "9", "Del", "4", "5", "6", "±", "1", "2", "3", "Clear", "0", ".", "Next" };
        foreach (string caption in keys)
        {
            string entry = caption;
            Button key = Key(caption);
            key.Font = new Font(Font.FontFamily, entry.Length == 1 ? 20 : 14, GraphicsUnit.Pixel);
            key.TabStop = false;
            key.Click += delegate { EnterKey(entry); };
            pad.Controls.Add(key);
            if (entry == "Next") pad.SetColumnSpan(key, 2);
        }
        var actions = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, Margin = Padding.Empty };
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        layout.Controls.Add(actions, 0, 2);
        Button cancel = Key("Cancel");
        cancel.DialogResult = DialogResult.Cancel;
        CancelButton = cancel;
        actions.Controls.Add(cancel);
        Button end = Key("End route");
        end.Enabled = route.Selected;
        end.Click += delegate { EndRoute = true; DialogResult = DialogResult.OK; };
        actions.Controls.Add(end);
        Button go = Key("Activate direct to");
        go.BackColor = Color.FromArgb(23, 91, 98);
        go.Click += delegate
        {
            bool latOk = GpsFix.Coordinate(fields[0].Text.Trim(), 90, out Latitude);
            bool lonOk = GpsFix.Coordinate(fields[1].Text.Trim(), 180, out Longitude);
            if (latOk && lonOk) { DialogResult = DialogResult.OK; return; }
            fields[latOk ? 1 : 0].Focus();
            feedback.Text = latOk ? "Longitude must be −180 to +180°." : "Latitude must be −90 to +90°.";
        };
        layout.Controls.Add(go, 1, 2);
        AcceptButton = go;
        Shown += delegate { fields[0].Focus(); fields[0].SelectAll(); };
    }

    private void EnterKey(string entry)
    {
        TextBox field = fields[active];
        if (entry == "Next") { fields[1 - active].Focus(); fields[active].SelectAll(); return; }
        field.Focus();
        if (entry == "Clear") field.Clear();
        else if (entry == "±")
        {
            field.Text = field.Text.StartsWith("-") ? field.Text.Substring(1) : "-" + field.Text.TrimStart('+');
            field.SelectionStart = field.TextLength;
        }
        else if (entry == "Del")
        {
            if (field.SelectionLength == 0 && field.SelectionStart > 0) field.Select(field.SelectionStart - 1, 1);
            field.SelectedText = "";
        }
        else field.SelectedText = entry;
    }
}

public sealed class AttitudeWindow : Form
{
    private readonly PoseHistory poses = new PoseHistory();
    private CompassSetup compassSetup;
    private float? ball;
    private long ballTime;
    private readonly ToolStripMenuItem compassMenu = new ToolStripMenuItem("Compass && IMU");
    private readonly ToolStripMenuItem previewMenu = new ToolStripMenuItem("Simulate air data && GPS") {
        CheckOnClick = true, ShortcutKeyDisplayString = "OFF"
    };
    private FlightPreview preview;
    private readonly GroundProximity proximity = new GroundProximity();
    private readonly PanelCallouts callouts = new PanelCallouts();
    public const string ProductTitle = "Ghetto GNC";
    private readonly ReadoutHistory history = new ReadoutHistory();
    private readonly TurnRateHistory turnHistory = new TurnRateHistory();
    private readonly SerialPort serial;
    private readonly Timer timer = new Timer();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private long lastFrame, nextOpen;
    private string pending = "";
    private string status = "Connecting";
    private string hint = "Opening the serial port";
    private BenchFrame frame;
    private readonly AttitudeReference reference = new AttitudeReference();
    private readonly FlightCues cues = new FlightCues();
    private readonly DirectTo route = new DirectTo();
    private readonly InstrumentButton waypoint = new InstrumentButton(true);
    private readonly InstrumentButton settings = new InstrumentButton(false);
    private readonly string calibrationPath;
    private bool spiMount;
    private string MountPath { get { return spiMount ? Path.ChangeExtension(calibrationPath, ".spi.txt") : calibrationPath; } }
    private string settingsMessage = "";
    private readonly ToolStripMenuItem level = new ToolStripMenuItem("Set level");
    private readonly ToolStripMenuItem front = new ToolStripMenuItem("Set forward direction");
    private readonly ToolTip tips = new ToolTip();
    private string notice = "";
    private long noticeUntil;

    public AttitudeWindow(string port)
    {
        serial = new SerialPort(String.IsNullOrWhiteSpace(port) ? "COM6" : port, 115200);
        serial.ReadBufferSize = 32768;
        serial.WriteTimeout = 300;
        string portKey = Convert.ToBase64String(System.Text.Encoding.UTF8.GetBytes(serial.PortName.ToUpperInvariant()))
            .TrimEnd('=').Replace('/', '_').Replace('+', '-');
        calibrationPath = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "Ghetto AHRS", "mount-" + portKey + ".txt");
        LoadMount();
        Text = ProductTitle + "   ·   Profile: " + cues.Profile.Name;
        ClientSize = new Size(800, 480);
        MinimumSize = SizeFromClientSize(new Size(480, 288));
        StartPosition = FormStartPosition.CenterScreen;
        AutoScaleMode = AutoScaleMode.None;
        DoubleBuffered = true;
        ResizeRedraw = true;
        BackColor = PanelInstrument.Background;
        Controls.AddRange(new Control[] { settings, waypoint });
        tips.SetToolTip(settings, "Settings and alignment (Ctrl+,)");
        settings.Click += delegate { ShowSettings(); };
        waypoint.AccessibleName = "Direct to waypoint";
        tips.SetToolTip(waypoint, "Enter or clear a GPS destination (Ctrl+D).");
        waypoint.Click += delegate { EditWaypoint(); };
        level.Click += delegate
        {
            if (!Fresh()) return;
            reference.SetLevel(frame, clock.ElapsedMilliseconds - lastFrame);
            SaveCalibration(reference.NormalSet ? "Level saved   /   Yaw zeroed   /   G aligned" : "Level saved   /   Yaw zeroed   /   G axis unset");
        };
        front.Click += delegate
        {
            if (reference.Step != AttitudeReference.FrontStep.Idle) CancelGesture();
            else if (Fresh()) { reference.BeginFront(frame); notice = ""; }
            SyncControls();
            Invalidate();
        };
        level.ToolTipText = "Hold level and point forward to zero roll, pitch and relative yaw.";
        front.ToolTipText = "Lift the chosen edge, then lower it.";
        PlaceControls();
        SyncControls();
        ContextMenuStrip = new ContextMenuStrip {
            AccessibleName = "Instrument settings", ShowImageMargin = false,
            BackColor = PanelInstrument.Surface, ForeColor = Color.WhiteSmoke,
            Padding = new Padding(6), Font = new Font("Segoe UI",10),
            Renderer = new InstrumentMenuRenderer()
        };
        var heading = new ToolStripLabel("Settings") {
            ForeColor = PanelInstrument.Ice, Font = new Font(ContextMenuStrip.Font,FontStyle.Bold),
            Padding = new Padding(0,7,0,7)
        };
        ContextMenuStrip.Items.AddRange(new ToolStripItem[] { heading, level, front, compassMenu });
        ContextMenuStrip.Opening += delegate { SyncControls(); };
        compassMenu.ShortcutKeys = Keys.Control | Keys.M;
        compassMenu.Click += delegate { OpenCompass(); };
        ContextMenuStrip.Items.Add(new ToolStripSeparator());
        var profiles = new ToolStripMenuItem("Aircraft profile");
        var da40 = new ToolStripMenuItem(AircraftProfile.DA40NG.Name) { Checked = true, ShortcutKeyDisplayString = "ACTIVE" };
        da40.Click += delegate {
            cues.Profile = AircraftProfile.DA40NG;
            Text = ProductTitle + "   ·   Profile: " + cues.Profile.Name;
        };
        profiles.DropDownItems.Add(da40);
        profiles.DropDown.Renderer = ContextMenuStrip.Renderer;
        ContextMenuStrip.Items.Add(profiles);
        ContextMenuStrip.Items.Add(previewMenu);
        var highStart = new ToolStripMenuItem("Restart at 5,000 ft AGL") { Enabled = false };
        highStart.Click += delegate { ResetPreview(5000); };
        ContextMenuStrip.Items.Add(highStart);
        previewMenu.CheckedChanged += delegate {
            previewMenu.ShortcutKeyDisplayString = previewMenu.Checked ? "ON" : "OFF";
            highStart.Enabled = previewMenu.Checked;
            ResetPreview(650);
            Invalidate();
        };
        var sizes = new ToolStripMenuItem("Panel size");
        ContextMenuStrip.Items.Add(sizes);
        var sizeMenu = (ToolStripDropDownMenu)sizes.DropDown;
        sizeMenu.ShowImageMargin = false;
        sizeMenu.Renderer = ContextMenuStrip.Renderer;
        sizeMenu.Padding = new Padding(6);
        AddPanelSize(sizes,"3.5-inch",Keys.Control | Keys.D1,new Size(480,320));
        AddPanelSize(sizes,"5-inch",Keys.Control | Keys.D2,new Size(800,480));
        ContextMenuStrip.Items.Add("Clear both references", null, delegate { reference.Clear(); SaveCalibration("Saved references cleared"); SyncControls(); });
        foreach (ToolStripItem item in ContextMenuStrip.Items)
            if (item is ToolStripMenuItem) item.Padding = new Padding(10, 9, 10, 9);
        timer.Interval = 16;
        timer.Tick += delegate {
            Poll();
            if (preview != null)
            {
                BenchFrame input = Fresh() ? frame : null;
                string quality;
                preview.Update(clock.ElapsedMilliseconds,reference.Apply(input),
                    reference.MagneticHeading(input,clock.ElapsedMilliseconds-lastFrame,out quality));
            }
            BenchFrame source = preview != null ? preview.Air : Fresh() ? frame : null;
            long now = clock.ElapsedMilliseconds;
            proximity.Update(now,source == null ? null : source.Agl,source == null ? null : source.PressureAltitude,
                preview != null ? 0 : now-lastFrame);
            if (preview == null) cues.SpeedLimits.Update(AirReading.Fresh(source == null ? null : source.Ias,now-lastFrame),cues.Profile);
            callouts.Update(proximity,preview,cues);
            SyncControls(); Invalidate();
            if (compassSetup != null) compassSetup.UpdateSample(frame,clock.ElapsedMilliseconds-lastFrame,reference);
        };
        timer.Start();
    }

    private void ResetPreview(double altitude)
    {
        proximity.Clear(); callouts.Clear();
        preview = previewMenu.Checked ? new FlightPreview(clock.ElapsedMilliseconds,cues.Profile,altitude) : null;
    }

    private bool Fresh() {
        long age = clock.ElapsedMilliseconds-lastFrame;
        return frame != null && (frame.GamePose.HasValue ? age*1000+frame.TimeUs-frame.PoseUs < 200000 : age < 750);
    }

    private void OpenCompass()
    {
        if (compassSetup != null) { compassSetup.Activate(); return; }
        using (var dialog = new CompassSetup(delegate(string id) {
            if (!Fresh() || !serial.IsOpen) return false;
            try { serial.Write("SAVE " + id + "\n"); return true; }
            catch (Exception ex) {
                if (!(ex is IOException || ex is TimeoutException || ex is InvalidOperationException)) throw;
                return false;
            }
        }))
        {
            compassSetup = dialog;
            try { dialog.ShowDialog(this); } finally { compassSetup = null; }
        }
    }
    private void LoadMount()
    {
        reference.Clear();
        history.Clear();
        turnHistory.Clear();
        settingsMessage = "";
        try { reference.Load(MountPath); }
        catch (InvalidDataException) { settingsMessage = "Invalid saved mount. Set Level and Front."; }
        catch (IOException) { settingsMessage = "Could not read saved mount."; }
        catch (UnauthorizedAccessException) { settingsMessage = "Could not read saved mount."; }
    }

    private void SyncControls()
    {
        bool calibrating = reference.Step != AttitudeReference.FrontStep.Idle;
        level.Enabled = Fresh() && !calibrating;
        front.Enabled = Fresh();
        front.Text = calibrating ? "Cancel front calibration" : "Set forward direction";
        front.AccessibleName = calibrating ? "Cancel front calibration" : "Set forward direction";
    }

    private void Notify(string message)
    {
        notice = message;
        noticeUntil = clock.ElapsedMilliseconds + 2200;
        Invalidate();
    }

    private void SaveCalibration(string success)
    {
        ball = null;
        history.Clear();
        turnHistory.Clear();
        try { reference.Save(MountPath); settingsMessage = ""; Notify(success); }
        catch (IOException) { settingsMessage = "Mount changed in memory. Save failed."; }
        catch (UnauthorizedAccessException) { settingsMessage = "Mount changed in memory. Save failed."; }
    }

    private void CancelGesture()
    {
        reference.CancelFront();
        Notify("Front calibration canceled");
    }

    private void ShowSettings()
    {
        ContextMenuStrip.Show(settings, new Point(settings.Width,settings.Height),ToolStripDropDownDirection.BelowLeft);
    }

    private void EditWaypoint()
    {
        using (var editor = new WaypointEditor(route, ClientSize))
        {
            if (editor.ShowDialog(this) != DialogResult.OK) return;
            if (editor.EndRoute) route.Clear();
            else route.Set(editor.Latitude, editor.Longitude);
            waypoint.SelectedRoute = route.Selected;
            waypoint.Invalidate();
        }
        Invalidate();
    }

    protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
    {
        if (keyData == (Keys.Control | Keys.Oemcomma)) { ShowSettings(); return true; }
        if (keyData == (Keys.Control | Keys.D)) { EditWaypoint(); return true; }
        if (keyData == Keys.Escape && reference.Step != AttitudeReference.FrontStep.Idle)
        {
            CancelGesture();
            SyncControls();
            return true;
        }
        return base.ProcessCmdKey(ref msg, keyData);
    }

    private void PlaceControls()
    {
        float scale = PanelInstrument.Scale(ClientSize);
        int tabWidth = (int)Math.Round(43*scale);
        settings.Bounds = new Rectangle(ClientSize.Width-tabWidth,0,tabWidth,(int)Math.Round(33*scale));
        waypoint.Bounds = Rectangle.Round(new RectangleF(ClientSize.Width-48*scale,
            ClientSize.Height-46*scale,42*scale,42*scale));
    }

    protected override void OnResize(EventArgs e)
    {
        base.OnResize(e);
        if (settings != null && waypoint != null) PlaceControls();
    }

    private void AddPanelSize(ToolStripMenuItem parent, string name, Keys shortcut, Size size)
    {
        ToolStripMenuItem item = new ToolStripMenuItem(
            String.Format("{0}   {1} \u00d7 {2}", name, size.Width, size.Height));
        item.ShortcutKeys = shortcut;
        item.Click += delegate { WindowState = FormWindowState.Normal; ClientSize = size; };
        item.Padding = new Padding(10,7,10,7);
        parent.DropDownItems.Add(item);
    }

    private void Missing(string label, string detail)
    {
        if (preview == null) { proximity.Clear(); callouts.Clear(); }
        poses.Clear();
        ball = null;
        history.Clear();
        turnHistory.Clear();
        reference.LostSignal();
        cues.Update(null, false, null);
        notice = "";
        frame = null;
        status = label;
        hint = detail;
    }

    private void Retry(string label, string detail)
    {
        Missing(label, detail);
        pending = "";
        nextOpen = clock.ElapsedMilliseconds + 1500;
        if (serial.IsOpen)
        {
            try { serial.Close(); }
            catch (IOException) { } // USB can disappear while closing.
        }
    }

    private void Poll()
    {
        long now = clock.ElapsedMilliseconds;
        try
        {
            if (!serial.IsOpen)
            {
                if (now < nextOpen) return;
                serial.Open();
                pending = "";
                Missing("Waiting", "Waiting for attitude reports");
            }
            string buffered = pending + serial.ReadExisting();
            string[] lines = buffered.Split('\n');
            pending = lines[lines.Length - 1];
            if (pending.Length > 2048) pending = "";
            for (int i = 0; i < lines.Length - 1; i++)
            {
                string line = lines[i].TrimEnd('\r');
                if (line.StartsWith("BNO085 UART-RVC bench mode.", StringComparison.Ordinal) || line == "BNO085 SPI compass mode.")
                    Missing("Waiting", "Waiting for attitude reports");
                else if (line == "IMU unavailable")
                    Missing("IMU unavailable", "Check IMU power and wiring");
                else if (line.StartsWith("DCD ",StringComparison.Ordinal))
                {
                    if (compassSetup != null) compassSetup.Acknowledge(line);
                }
                else
                {
                    BenchFrame sample = BenchFrame.Parse(line);
                    if (sample == null) continue;
                    if (frame != null && sample.GamePose.HasValue && (frame.Session != sample.Session || sample.TimeUs < frame.TimeUs))
                        Missing("Waiting","IMU restarted");
                    if (spiMount != sample.CompassMode) { spiMount = sample.CompassMode; LoadMount(); }
                    frame = sample;
                    poses.Add(frame);
                    poses.PairRange(frame);
                    reference.OnSample(frame);
                    if (reference.ObserveFront(frame)) SaveCalibration("Front saved   /   Relative yaw zeroed");
                    float? slip = reference.SlipG(frame,0);
                    long tick = frame.GamePose.HasValue ? frame.TimeUs/1000 : now;
                    if (!slip.HasValue || !ball.HasValue || tick < ballTime || tick-ballTime > 200) ball = slip;
                    else ball += (slip.Value-ball.Value)*(float)(1-Math.Exp(-(tick-ballTime)/220.0));
                    ballTime = tick;
                    turnHistory.Add(frame.TimeUs-(frame.Gyro == null ? 0 : frame.Gyro.AgeUs),reference.TurnRate(frame,0));
                    history.Add(now, reference.Apply(frame), reference.LoadG(frame,0), frame.AccelerationAge,
                        frame.GamePose.HasValue ? (long?)frame.PoseUs : null,
                        frame.GamePose.HasValue ? (long?)frame.AccelUs : null);
                    lastFrame = now;
                    status = "Live";
                }
            }
            if (frame != null && now - lastFrame >= 750)
                Missing("Signal lost", "Waiting for fresh attitude data");
        }
        catch (UnauthorizedAccessException) { Retry("Port busy", "Close other viewers using " + serial.PortName); }
        catch (IOException) { Retry("Disconnected", "Check USB and the selected port"); }
        catch (InvalidOperationException) { Retry("Disconnected", "Waiting for the serial port"); }
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        long age = clock.ElapsedMilliseconds - lastFrame;
        BenchFrame raw = Fresh() ? frame : null;
        BenchFrame pose = reference.Apply(raw);
        if (raw != null && raw.GamePose.HasValue)
        {
            long target = Math.Min(raw.PoseUs,raw.TimeUs+age*1000-55000);
            Quaternion? smooth = poses.At(target);
            if (smooth.HasValue) pose = reference.ApplyPose(smooth.Value);
        }
        float? ias = AirReading.Fresh(raw == null ? null : raw.Ias, age);
        cues.Update(pose, reference.Aligned && reference.Step == AttitudeReference.FrontStep.Idle, ias);
        route.Update(raw == null ? null : raw.Gps, age, !reference.Aligned ||
            reference.Step != AttitudeReference.FrontStep.Idle || !String.IsNullOrEmpty(cues.Warnings) || !String.IsNullOrEmpty(cues.Cautions));
        string message = settingsMessage.Length > 0 ? settingsMessage : clock.ElapsedMilliseconds < noticeUntil ? notice : "";
        bool turnFresh = reference.TurnRate(raw,age).HasValue;
        PanelInstrument.Draw(e.Graphics, ClientSize, pose, serial.PortName, raw == null && frame != null ? "Signal lost" : status,
            hint, reference, message, raw, age, cues, history.At(clock.ElapsedMilliseconds), route,
            reference.SlipG(raw,age).HasValue ? ball : null, turnFresh ? turnHistory.Indication : null,
            turnFresh ? turnHistory.Digits : null,preview,
            preview == null && (callouts.Text == "VNE" || callouts.Text == "CAUTION SPEED") ? null : callouts.Text,callouts.Warning);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing) { timer.Dispose(); serial.Dispose(); tips.Dispose(); ContextMenuStrip.Dispose(); }
        base.Dispose(disposing);
    }

    public static void Run(string port)
    {
        Application.EnableVisualStyles();
        using (AttitudeWindow window = new AttitudeWindow(port)) Application.Run(window);
    }
}

internal sealed class InstrumentMenuRenderer : ToolStripRenderer
{
    private static readonly Color Edge = Color.FromArgb(68,91,104);
    protected override void OnRenderToolStripBackground(ToolStripRenderEventArgs e)
    {
        e.Graphics.Clear(PanelInstrument.Surface);
    }
    protected override void OnRenderToolStripBorder(ToolStripRenderEventArgs e)
    {
        using (var pen = new Pen(Edge))
            e.Graphics.DrawRectangle(pen,0,0,e.ToolStrip.Width-1,e.ToolStrip.Height-1);
    }
    protected override void OnRenderMenuItemBackground(ToolStripItemRenderEventArgs e)
    {
        if (!e.Item.Enabled || (!e.Item.Selected && !e.Item.Pressed)) return;
        using (var brush = new SolidBrush(Color.FromArgb(35,60,73)))
            e.Graphics.FillRectangle(brush,1,1,e.Item.Width-2,e.Item.Height-2);
        using (var pen = new Pen(PanelInstrument.Ice,2))
            e.Graphics.DrawLine(pen,2,5,2,e.Item.Height-5);
    }
    protected override void OnRenderItemText(ToolStripItemTextRenderEventArgs e)
    {
        bool shortcut = (e.TextFormat & TextFormatFlags.Right) != 0;
        e.TextColor = !e.Item.Enabled || shortcut ? Color.FromArgb(147,166,174) :
            e.Item is ToolStripLabel ? PanelInstrument.Ice : Color.FromArgb(235,243,246);
        base.OnRenderItemText(e);
    }
    protected override void OnRenderArrow(ToolStripArrowRenderEventArgs e)
    {
        float x = e.ArrowRectangle.Left + e.ArrowRectangle.Width/2f;
        float y = e.ArrowRectangle.Top + e.ArrowRectangle.Height/2f;
        int side = e.Direction == ArrowDirection.Left ? -1 : 1;
        GraphicsState state = e.Graphics.Save();
        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
        using (var pen = new Pen(PanelInstrument.Ice,1.5f))
            e.Graphics.DrawLines(pen,new[] { new PointF(x-2*side,y-4),new PointF(x+2*side,y),new PointF(x-2*side,y+4) });
        e.Graphics.Restore(state);
    }
    protected override void OnRenderSeparator(ToolStripSeparatorRenderEventArgs e)
    {
        using (var pen = new Pen(Edge))
            e.Graphics.DrawLine(pen,10,e.Item.Height/2,e.Item.Width-10,e.Item.Height/2);
    }
}

internal sealed class InstrumentButton : Button
{
    private readonly bool cornerTab;
    public bool SelectedRoute;
    private bool hover, pressed;

    public InstrumentButton(bool directTo)
    {
        cornerTab = !directTo;
        AccessibleName = directTo ? "Direct to waypoint" : "Settings";
        AccessibleRole = AccessibleRole.PushButton;
        Cursor = Cursors.Hand;
        SetStyle(ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw |
                 ControlStyles.SupportsTransparentBackColor, true);
        BackColor = directTo ? PanelInstrument.Surface : Color.Transparent;
    }

    protected override void OnMouseEnter(EventArgs e) { base.OnMouseEnter(e); hover = true; Invalidate(); }
    protected override void OnMouseLeave(EventArgs e) { base.OnMouseLeave(e); hover = pressed = false; Invalidate(); }
    protected override void OnMouseDown(MouseEventArgs e) { base.OnMouseDown(e); pressed = e.Button == MouseButtons.Left; Invalidate(); }
    protected override void OnMouseUp(MouseEventArgs e) { base.OnMouseUp(e); pressed = false; Invalidate(); }

    private GraphicsPath CornerEdge(float inset)
    {
        float r = Height*.46f;
        var path = new GraphicsPath();
        path.AddLine(inset,0,inset,Height-r);
        path.AddArc(inset,Height-2*r+inset,2*(r-inset),2*(r-inset),180,-90);
        path.AddLine(r,Height-inset,Width,Height-inset);
        return path;
    }

    protected override void OnSizeChanged(EventArgs e)
    {
        base.OnSizeChanged(e);
        if (cornerTab && Width > 0 && Height > 0)
        {
            // Clip the native child window too. The animated horizon owns the exposed corner.
            using (GraphicsPath shape = CornerEdge(0))
            {
                shape.AddLine(Width,Height,Width,0);
                shape.CloseFigure();
                Region = new Region(shape);
            }
        }
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        Graphics g = e.Graphics;
        bool directTo = !cornerTab;
        Color ink = directTo && SelectedRoute ? PanelInstrument.Magenta : PanelInstrument.Ice;
        Color face = directTo ? PanelInstrument.Surface : Color.FromArgb(38,62,75);
        Color fill = pressed ? Color.FromArgb(43,67,78) : hover ? Color.FromArgb(49,78,91) : face;
        g.SmoothingMode = SmoothingMode.AntiAlias;
        if (directTo) g.Clear(fill);
        else
        {
            using (GraphicsPath facePath = CornerEdge(0))
            using (var enamel = new LinearGradientBrush(ClientRectangle,fill,
                       pressed ? PanelInstrument.Surface : Color.FromArgb(23,49,64),LinearGradientMode.Vertical))
            {
                facePath.AddLine(Width,Height,Width,0);
                facePath.CloseFigure();
                g.FillPath(enamel,facePath);
            }
            float stroke = Math.Max(1,Height/33f);
            using (GraphicsPath edge = CornerEdge(stroke*.65f))
            using (var rim = new Pen(Focused && ShowFocusCues ? ink : Color.FromArgb(92,138,151),stroke))
                g.DrawPath(rim,edge);
        }
        g.TranslateTransform(Width*(directTo ? .5f : .54f),Height*(directTo ? .5f : .48f));
        float scale = Math.Min(Width,Height)/34f;
        g.ScaleTransform(scale,scale);
        using (Pen pen = new Pen(ink,1.45f))
        {
            pen.LineJoin = LineJoin.Round;
            if (directTo)
            {
                // The avionics Direct-To key uses a D pierced by a horizontal arrow.
                g.DrawLine(pen,-7,-7,-7,7);
                g.DrawArc(pen,-14,-7,14,14,-90,180);
                g.DrawLine(pen,-11,0,10,0);
                g.DrawLines(pen,new PointF[] {new PointF(6,-4),new PointF(10,0),new PointF(6,4)});
            }
            else
            {
                var teeth = new PointF[32];
                for (int i=0;i<teeth.Length;i++)
                {
                    double angle = Math.PI*2*(i-.5)/teeth.Length;
                    float radius = (i%4 == 1 || i%4 == 2) ? 9 : 7;
                    teeth[i] = new PointF(radius*(float)Math.Cos(angle),radius*(float)Math.Sin(angle));
                }
                g.DrawPolygon(pen,teeth);
                g.DrawEllipse(pen,-3,-3,6,6);
            }
            if (directTo && Focused && ShowFocusCues) g.DrawRectangle(pen,-14,-13,28,26);
        }
    }
}

public static class PanelInstrument
{
    public static readonly Color Background = Color.FromArgb(10, 17, 25);
    public static readonly Color Ice = Color.FromArgb(121, 225, 228);
    internal static readonly Color Surface = Color.FromArgb(19, 31, 42);
    private static readonly Color Divider = Color.FromArgb(58, 79, 91);
    private static readonly Color TextColor = Color.FromArgb(241, 246, 245);
    private static readonly Color Muted = Color.FromArgb(172, 194, 201);
    private static readonly Color Amber = Color.FromArgb(255, 205, 91);
    private static readonly Color Green = Color.FromArgb(112, 232, 183);
    private static readonly Color Sky = Color.FromArgb(21, 52, 86);
    private static readonly Color Ground = Color.FromArgb(64, 44, 43);

    internal static GraphicsPath Bevel(float x, float y, float w, float h, float cut)
    {
        GraphicsPath path = new GraphicsPath();
        path.AddPolygon(new PointF[] { new PointF(x + cut, y), new PointF(x + w, y),
            new PointF(x + w, y + h - cut), new PointF(x + w - cut, y + h),
            new PointF(x, y + h), new PointF(x, y + cut) });
        return path;
    }

    internal static float Scale(Size size)
    {
        return Math.Min(size.Width / 480f,size.Height / 288f);
    }

    private static void Fill(Graphics g, Color color, float x, float y, float w, float h)
    {
        using (Brush brush = new SolidBrush(color)) g.FillRectangle(brush, x, y, w, h);
    }

    private static void Line(Graphics g, Color color, float weight, float x, float y, float x2, float y2)
    {
        using (Pen pen = new Pen(color, weight)) g.DrawLine(pen, x, y, x2, y2);
    }

    internal static void Label(Graphics g, string value, float x, float y, float size, Color color,
        bool bold = false, StringAlignment align = StringAlignment.Near)
    {
        using (Font font = new Font("Bahnschrift", size, bold ? FontStyle.Bold : FontStyle.Regular, GraphicsUnit.Pixel))
        using (Brush brush = new SolidBrush(color))
        using (StringFormat format = new StringFormat(StringFormat.GenericTypographic))
        {
            format.Alignment = align;
            format.LineAlignment = StringAlignment.Center;
            g.DrawString(value, font, brush, new PointF(x, y), format);
        }
    }

    private static void Triangle(Graphics g, Color color, PointF a, PointF b, PointF c)
    {
        using (Brush brush = new SolidBrush(color)) g.FillPolygon(brush, new PointF[] { a, b, c });
    }

    internal static readonly Color Magenta = Color.FromArgb(250, 138, 244);

    private static void GroundGrid(Graphics g, float yaw, float focal, FlightPreview preview)
    {
        // The camera is one arbitrary unit above a fixed plane. In horizon coordinates
        // a ground point at pixel (x,y) lies x/y units right and focal/y units ahead.
        RectangleF visible = g.VisibleClipBounds;
        float farEdge = focal / 20f;
        if (visible.Bottom <= farEdge || visible.Width <= 0) return;
        visible = RectangleF.FromLTRB(visible.Left,Math.Max(visible.Top,farEdge),visible.Right,visible.Bottom);
        double angle = (preview == null ? yaw : preview.Track) * Math.PI / 180;
        float sin = (float)Math.Sin(angle), cos = (float)Math.Cos(angle);
        GraphicsState state = g.Save();
        g.SetClip(visible,CombineMode.Intersect);
        Color sand = Color.FromArgb(247,217,179);
        using (var fade = new LinearGradientBrush(new PointF(0,farEdge),new PointF(0,focal*4),
                   Color.FromArgb(0,sand), Color.FromArgb(54,sand)))
        {
            fade.InterpolationColors = new ColorBlend {
                Positions = new[] { 0f, .06f, .23f, 1f },
                Colors = new[] { Color.FromArgb(0,sand), Color.FromArgb(34,sand), Color.FromArgb(52,sand), Color.FromArgb(54,sand) }
            };
            fade.WrapMode = WrapMode.TileFlipY;
            using (var pen = new Pen(fade,.8f))
            {
                // Unequal spacing and an off-centre origin distinguish quarter and half turns.
                // Project fixed metre-spaced lines relative to the moving camera.
                double height = preview == null ? 1 : preview.CameraHeight;
                double scale = preview == null ? 1 : 650*.3048;
                double east = preview == null ? 0 : preview.East, north = preview == null ? 0 : preview.North;
                double stride = Math.Pow(2,Math.Max(0,Math.Floor(Math.Log(height/scale,2))));
                double dx = .87*scale*stride, dy = 1.18*scale*stride;
                GroundLines(g,pen,visible,cos,sin*focal,(float)(dx/height),(float)((.28*scale-east)%dx/height));
                GroundLines(g,pen,visible,-sin,cos*focal,(float)(dy/height),(float)((.43*scale-north)%dy/height));
            }
        }
        g.Restore(state);
    }

    private static void GroundLines(Graphics g, Pen pen, RectangleF view, float right, float ahead,
                                    float interval, float origin)
    {
        float a = right*view.Left + ahead, b = right*view.Right + ahead;
        float lo = Math.Min(a,b), hi = Math.Max(a,b);
        int first = (int)Math.Ceiling((Math.Min(lo/view.Top,lo/view.Bottom)-origin)/interval);
        int last = (int)Math.Floor((Math.Max(hi/view.Top,hi/view.Bottom)-origin)/interval);
        for (int i = first; i <= last; i++)
        {
            // A fixed world coordinate k projects to the straight line right*x + ahead = k*y.
            float k = origin+i*interval;
            if (right == 0 && k == 0) continue;
            if (Math.Abs(right) >= Math.Abs(k))
                g.DrawLine(pen,(k*view.Top-ahead)/right,view.Top,(k*view.Bottom-ahead)/right,view.Bottom);
            else
                g.DrawLine(pen,view.Left,a/k,view.Right,b/k);
        }
    }

    private static void Horizon(Graphics g, RectangleF box, BenchFrame frame, FlightCues cues, DirectTo route, FlightPreview preview)
    {
        GraphicsState original = g.Save();
        g.SetClip(box,CombineMode.Intersect);
        g.TranslateTransform(box.Left + box.Width / 2, box.Top + box.Height / 2 + 6);
        GraphicsState aircraft = g.Save();
        float instrumentHeight = Math.Min(box.Height,box.Width*.68f);
        float spacing = instrumentHeight / 58f;
        bool groundOnly = frame == null;
        if (groundOnly) frame = preview.Air; // Level scene for the explicitly enabled offline preview.
        g.RotateTransform(-frame.Roll);
        g.TranslateTransform(0, frame.Pitch * spacing);
        float extent = box.Width+box.Height+Math.Abs(frame.Pitch*spacing)+8;
        Fill(g,Sky,-extent,-extent,2*extent,extent);
        Fill(g,Ground,-extent,0,2*extent,extent);
        float fade = box.Height * 0.76f;
        using (Brush skyFade = new LinearGradientBrush(new PointF(0,-fade), new PointF(0,0),
            Sky, Color.FromArgb(63, 143, 166)))
            g.FillRectangle(skyFade, -extent, -fade, 2*extent, fade);
        using (Brush groundFade = new LinearGradientBrush(new PointF(0,0), new PointF(0,fade),
            Color.FromArgb(153, 103, 75), Ground))
            g.FillRectangle(groundFade, -extent, 0, 2*extent, fade);
        GroundGrid(g,frame.Yaw,spacing*(float)(180/Math.PI),preview);
        Line(g, Color.FromArgb(48, 213, 250, 255), 5, -extent, 0, extent, 0);
        Line(g, TextColor, 1.25f, -extent, 0, extent, 0);
        if (groundOnly) { g.Restore(original); return; }
        // Reserve the bank scale's outer annulus for its own ticks and pointer.
        float ladderRadius = instrumentHeight / 2 - 34;
        for (int deg = -90; deg <= 90; deg += 5)
        {
            if (deg == 0) continue;
            float y = -deg * spacing;
            bool major = deg % 10 == 0;
            float halfMark = major ? 45 : 13;
            float distance = Math.Abs(frame.Pitch * spacing + y) + 6;
            if (halfMark * halfMark + distance * distance > ladderRadius * ladderRadius) continue;
            float length = major ? 27 : 13;
            using (Pen pitchMark = new Pen(TextColor, 1.05f))
            {
                if (deg < 0 && major) pitchMark.DashStyle = DashStyle.Dash;
                g.DrawLine(pitchMark,-length,y,-4,y);
                g.DrawLine(pitchMark,4,y,length,y);
            }
            if (major)
            {
                float tip = y + Math.Sign(deg) * 3;
                Line(g, TextColor, 1.3f, -length, y, -length, tip);
                Line(g, TextColor, 1.3f, length, y, length, tip);
                Label(g, deg.ToString(), length + 5, y, 10, TextColor, true);
            }
        }
        g.Restore(aircraft);

        // Fixed bank scale with a sky pointer following the horizon.
        float radius = instrumentHeight / 2 - 30;
        using (Pen arc = new Pen(Color.FromArgb(145, TextColor), 1))
            g.DrawArc(arc, -radius, -radius, radius * 2, radius * 2, 210, 120);
        foreach (int angle in new int[] { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 })
        {
            GraphicsState restore = g.Save();
            g.RotateTransform(angle);
            Line(g, TextColor, angle % 30 == 0 ? 2 : 1, 0, -radius,
                0, -radius + (angle % 30 == 0 ? 7 : 4));
            g.Restore(restore);
        }
        GraphicsState pointer = g.Save();
        g.RotateTransform(-frame.Roll);
        Triangle(g, Amber, new PointF(0, -radius + 2), new PointF(-4, -radius + 10), new PointF(4, -radius + 10));
        g.Restore(pointer);
        if (cues.WingsLevelDirection != 0)
        {
            int turn = cues.WingsLevelDirection;
            float r = radius - 31;
            Color ink = cues.BankWarning ? Color.FromArgb(255, 115, 105) : Amber;
            using (Pen outline = new Pen(Background, 5))
            using (Pen stroke = new Pen(ink, 2.5f))
            {
                g.DrawArc(outline, -r, -r, 2*r, 2*r, 270, 30*turn);
                g.DrawArc(stroke, -r, -r, 2*r, 2*r, 270, 30*turn);
            }
            GraphicsState arrow = g.Save();
            g.RotateTransform(30 * turn);
            Triangle(g, ink, new PointF(5*turn, -r), new PointF(-4*turn, -r-4), new PointF(-4*turn, -r+4));
            g.Restore(arrow);
        }
        if (cues.HorizonDirection != 0)
        {
            GraphicsState arrows = g.Save();
            g.RotateTransform(-frame.Roll);
            int toward = cues.HorizonDirection;
            // Keep both chevrons inside the lens and clear of the fixed aircraft symbol.
            float span = 57 - 32 * (float)Math.Abs(Math.Sin(frame.Roll * Math.PI / 180));
            foreach (float x in new float[] { -span, span })
            {
                PointF[] vee = { new PointF(x - 10, toward * 12), new PointF(x, toward * 20),
                    new PointF(x + 10, toward * 12) };
                using (Pen outline = new Pen(Background, 5.5f)) g.DrawLines(outline, vee);
                using (Pen stroke = new Pen(Amber, 3)) g.DrawLines(stroke, vee);
            }
            g.Restore(arrows);
        }
        if (route != null && route.TrackError.HasValue)
        {
            // Lateral-only steering bar. A bar right of the aircraft denotes a rightward track correction.
            float offset = (float)Math.Max(-52, Math.Min(52, route.TrackError.Value * 2));
            Line(g, Background, 5, offset, -15, offset, 15);
            Line(g, Magenta, 2.7f, offset, -15, offset, 15);
        }
        foreach (int side in new int[] { -1, 1 })
        {
            PointF[] wing = { new PointF(side * 52, 0), new PointF(side * 19, 0),
                new PointF(side * 13, 6), new PointF(side * 8, 6) };
            using (Pen border = new Pen(Background, 5)) g.DrawLines(border, wing);
            using (Pen marker = new Pen(Amber, 2.6f)) g.DrawLines(marker, wing);
        }
        using (Brush dot = new SolidBrush(Amber)) g.FillEllipse(dot, -3, -3, 6, 6);
        using (Pen edge = new Pen(Background, 1)) g.DrawEllipse(edge, -3, -3, 6, 6);
        g.Restore(original);
    }

    private static readonly Color InvalidRed = Color.FromArgb(255,130,123);

    private static void DataFlag(Graphics g, float x, float y, string state, float size = 11)
    {
        string text;
        switch (state)
        {
            case "No return": text = "NO RETURN"; break;
            case "Set QNH": text = "SET QNH"; break;
            case "No fix": text = "NO FIX"; break;
            case "Calibrate compass": text = "CAL MAG"; break;
            case "Set Level and Front": text = "ALIGN"; break;
            case "Nose vertical": text = "VERTICAL"; break;
            default: text = "INOP"; break;
        }
        if (text != "INOP")
        {
            Label(g,text,x,y,size,Amber,true);
            return;
        }
        Color ink = state == "Not configured" || state == "No feed" ? Muted : InvalidRed;
        float arm = size*.28f, cx = x+arm;
        Line(g,ink,1.5f,cx-arm,y-arm,cx+arm,y+arm);
        Line(g,ink,1.5f,cx-arm,y+arm,cx+arm,y-arm);
        Label(g,text,x+2*arm+4,y,size,ink,true);
    }

    private static void SpeedBand(Graphics g, float x, float center, float pixelsPerKt, float current,
        float low, float high, float top, float bottom, Color color)
    {
        float start = Math.Max(top, center + (current-high)*pixelsPerKt);
        float end = Math.Min(bottom, center + (current-low)*pixelsPerKt);
        if (end > start) Fill(g,color,x,start,2,end-start);
    }

    private static void AirTape(Graphics g, RectangleF bounds, AirReading reading, long age,
        bool speed, bool msl, string missingState, AircraftProfile profile)
    {
        float? value = AirReading.Fresh(reading,age);
        float edge = speed ? bounds.Right - 2 : bounds.Left + 2;
        int inward = speed ? -1 : 1;
        float centerX = bounds.Left + bounds.Width/2;
        float top = bounds.Top+19, bottom = bounds.Bottom-20;
        float centerY = (top + bottom) / 2;
        RectangleF face = value.HasValue ? bounds : new RectangleF(bounds.Left,centerY-24,bounds.Width,40);
        Color outside = Color.FromArgb(188,Background), inside = Color.FromArgb(90,Background);
        if (value.HasValue)
        {
            using (var wash = new LinearGradientBrush(face,speed ? outside : inside,speed ? inside : outside,0f))
                g.FillRectangle(wash,face);
        }
        else InstrumentTile(g,face);
        Label(g,speed ? "IAS" : "ALT",face.Left+5,face.Top+8,10,TextColor,true);
        string units = speed ? "KT" : msl ? "FT MSL" : "FT STD";
        Label(g,units,face.Right-4,face.Top+8,8,Muted,true,StringAlignment.Far);
        if (!value.HasValue)
        {
            DataFlag(g,face.Left+5,face.Top+27,reading == null ? missingState : AirReading.Status(reading,age));
            return;
        }
        Line(g,Muted,.7f,edge,top,edge,bottom);
        int minor = speed ? 2 : 20;
        float pixelsPerUnit = speed ? 1.9f : .19f;
        int first = (int)Math.Ceiling((value.Value+(centerY-bottom)/pixelsPerUnit)/minor)*minor;
        int last = (int)Math.Floor((value.Value+(centerY-top)/pixelsPerUnit)/minor)*minor;
        for (int tick = first; tick <= last; tick += minor)
        {
            if (speed && tick < 0) continue;
            float y = centerY - (tick-value.Value)*pixelsPerUnit;
            bool major = tick % (5*minor) == 0;
            Line(g,major ? TextColor : Muted,major ? 1.2f : .8f,edge,y,edge+inward*(major ? 9 : 4),y);
            if (major && y >= top+5 && y <= bottom-5 && Math.Abs(y-centerY)>17)
                Label(g,tick.ToString(CultureInfo.InvariantCulture),edge+inward*13,y,12,TextColor,false,
                    speed ? StringAlignment.Far : StringAlignment.Near);
        }
        if (speed)
        {
            // Fixed DA40 NG AFM markings share a scale with the moving ticks.
            SpeedBand(g,edge+1,centerY,pixelsPerUnit,value.Value,profile.GreenStart,profile.Vno,top,bottom,Green);
            SpeedBand(g,edge+1,centerY,pixelsPerUnit,value.Value,profile.Vno,profile.Vne,top,bottom,Amber);
            SpeedBand(g,edge+4,centerY,pixelsPerUnit,value.Value,profile.WhiteStart,profile.WhiteEnd,top,bottom,TextColor);
            float redline = centerY + (value.Value-profile.Vne)*pixelsPerUnit;
            if (redline >= top && redline <= bottom)
                Line(g,Color.Salmon,2,edge-5,redline,edge+6,redline);
        }
        float outer = speed ? bounds.Left+2 : bounds.Right-2;
        float shoulder = edge+inward*7;
        PointF[] cursor = {new PointF(outer,centerY-11),new PointF(shoulder,centerY-11),
            new PointF(edge,centerY),new PointF(shoulder,centerY+11),new PointF(outer,centerY+11)};
        Color ink = TextColor;
        Color rim = Ice;
        if (speed && value >= profile.Vne) ink = rim = Color.Salmon;
        else if (speed && value > profile.Vno) ink = rim = Amber;
        using (var cursorFace = new SolidBrush(Background)) g.FillPolygon(cursorFace,cursor);
        using (var outline = new Pen(rim,1)) g.DrawPolygon(outline,cursor);
        Label(g,value.Value.ToString("0",CultureInfo.InvariantCulture),
            centerX+inward*2,centerY,speed ? 19 : 17,ink,true,StringAlignment.Center);
        if (reading.TrendFpm.HasValue)
            Label(g,"VS "+reading.TrendFpm.Value.ToString("+0;-0;0",CultureInfo.InvariantCulture)+" fpm",
                bounds.Left+2,bounds.Bottom-8,9,TextColor);
    }

    private static void InstrumentTile(Graphics g, RectangleF box)
    {
        const float diameter = 8;
        using (var path = new GraphicsPath())
        using (var fill = new SolidBrush(Color.FromArgb(210,Background)))
        using (var outline = new Pen(Color.FromArgb(100,Muted),.6f))
        {
            path.AddArc(box.Left,box.Top,diameter,diameter,180,90);
            path.AddArc(box.Right-diameter,box.Top,diameter,diameter,270,90);
            path.AddArc(box.Right-diameter,box.Bottom-diameter,diameter,diameter,0,90);
            path.AddArc(box.Left,box.Bottom-diameter,diameter,diameter,90,90);
            path.CloseFigure();
            g.FillPath(fill,path);
            g.DrawPath(outline,path);
        }
    }

    private static void LaserAltitude(Graphics g, RectangleF box, AirReading reading, long age, string missingState)
    {
        float? value = AirReading.Fresh(reading,age);
        if (!value.HasValue || !reading.TrendFpm.HasValue) { box.Y += 6; box.Height -= 6; }
        InstrumentTile(g,box);
        Label(g,"AGL",box.Left+5,box.Top+8,10,TextColor,true);
        Label(g,"FT",box.Right-4,box.Top+8,8,Muted,true,StringAlignment.Far);
        if (!value.HasValue) { DataFlag(g,box.Left+5,box.Top+24,reading == null ? missingState : AirReading.Status(reading,age)); return; }
        Label(g,value.Value.ToString("0",CultureInfo.InvariantCulture),box.Left+5,box.Top+22,16,TextColor,true);
        if (reading.TrendFpm.HasValue)
        {
            float rate = reading.TrendFpm.Value;
            string trend = rate == 0 ? "0" : (rate > 0 ? "↓ " : "↑ ")+Math.Abs(rate).ToString("0",CultureInfo.InvariantCulture);
            Label(g,trend+" fpm",box.Left+5,box.Top+35,9,Muted);
        }
    }

    private static void Plate(Graphics g, RectangleF box)
    {
        using (GraphicsPath edge = Bevel(box.X, box.Y, box.Width, box.Height, 4))
        using (Brush face = new SolidBrush(Color.FromArgb(226, Background)))
        using (Pen rim = new Pen(Color.FromArgb(130, Divider), 0.8f))
        {
            g.FillPath(face, edge);
            g.DrawPath(rim, edge);
        }
    }

    private static string SignedValue(float? value, string unit)
    {
        float rounded = (float)Math.Round(value.GetValueOrDefault(), 1);
        return value.HasValue
            ? rounded.ToString("+0.0;-0.0;0.0", CultureInfo.InvariantCulture) + unit : "\u2014";
    }

    private static void Readout(Graphics g, float x, float top, string label, float? value, string unit)
    {
        Label(g,label,x,top+12,9,Muted,true);
        if (value.HasValue) Label(g,SignedValue(value,unit),x,top+31,16,TextColor,true);
        else DataFlag(g,x,top+31,"Invalid",10);
    }

    private static string TrueCourse(double value)
    {
        return ((int)Math.Round(value) % 360).ToString("000", CultureInfo.InvariantCulture) + "°T";
    }

    private static void Navigation(Graphics g, RectangleF box, DirectTo route)
    {
        if (route == null || !route.Selected) return;
        float x = box.Left, y = box.Top;
        string detail = route.Distance.HasValue
            ? (route.Bearing.HasValue ? "BRG " + TrueCourse(route.Bearing.Value) + "   " : "") +
              route.Distance.Value.ToString("0.#", CultureInfo.InvariantCulture) + " NM"
            : String.Format(CultureInfo.InvariantCulture, "{0:F2}°  {1:F2}°", route.Latitude, route.Longitude);
        Plate(g, box);
        Label(g, "FD   " + route.Mode, x+6,y+9,11,Magenta,true);
        Label(g, detail, x+6,y+23,10,TextColor);
    }

    private static void CompassRibbon(Graphics g, RectangleF box, BenchFrame raw, long age, AttitudeReference reference)
    {
        float center = box.X + box.Width / 2;

        string state;
        int coastSeconds;
        float? heading = reference.RibbonHeading(raw,age,out state,out coastSeconds);
        if (!heading.HasValue)
        {
            Label(g,"HDG MAG",center-4,box.Top+15,10,Muted,true,StringAlignment.Far);
            DataFlag(g,center+4,box.Top+15,state);
            return;
        }
        GraphicsState clipped = g.Save();
        g.SetClip(RectangleF.Inflate(box,-2,-1), CombineMode.Intersect);
        float h = heading.Value;
        bool relative = state == "REL", magnetic = state == "MAG";
        int first = (int)Math.Floor((h-40)/5)*5;
        for (int tick = first; tick <= h+40; tick += 5)
        {
            float x = center + (tick-h)*3.2f;
            int deg = (tick+360)%360;
            bool major = deg%10 == 0;
            if (magnetic || Math.Abs(x-center) > 26)
                Line(g, major ? Muted : Divider, 1, x,box.Bottom-2,x,box.Bottom-(major ? 9 : 6));
            if (!major || Math.Abs(x-center) < 37 || x < box.Left+11 || x > box.Right-11) continue;
            string mark = relative ? (((deg+180)%360)-180).ToString("+0;-0;0",CultureInfo.InvariantCulture) :
                deg%90 == 0 ? new [] {"N","E","S","W"}[deg/90] : deg.ToString("000");
            Label(g,mark,x,box.Top+11,11,magnetic && deg%90 == 0 ? Ice : TextColor,true,StringAlignment.Center);
        }

        string degrees = relative ? Math.Round(h).ToString("+0;-0;0",CultureInfo.InvariantCulture) :
            ((int)Math.Round(h)%360).ToString("000");
        Label(g,degrees+(magnetic ? "°M" : "°"),center,box.Top+(magnetic ? 11 : 9),18,
            magnetic ? TextColor : Amber,true,StringAlignment.Center);
        if (magnetic)
            Triangle(g,Ice,new PointF(center-3,box.Top+21),new PointF(center+3,box.Top+21),new PointF(center,box.Top+25));
        else
            Label(g,state == "GYRO" ? "GYRO "+coastSeconds+"s" : state,center,box.Top+23,9,Amber,true,StringAlignment.Center);
        g.Restore(clipped);
    }

    private static void GpsReadout(Graphics g, float top, GpsFix fix, long age, string missingState, bool preview)
    {
        string state = fix == null ? missingState : GpsFix.Status(fix,age);
        Label(g, "GPS", 284, top + 8, 10, Ice, true);
        if (state != "Fix") { DataFlag(g,284,top+24,state); return; }
        Label(g,"FIX",425,top+8,9,preview ? Amber : Green,true,StringAlignment.Far);
        Label(g,"GS",284,top+24,10,Muted,true);
        if (fix.Speed.HasValue) Label(g,fix.Speed.Value.ToString("0",CultureInfo.InvariantCulture)+" kt",302,top+24,13,TextColor,true);
        else DataFlag(g,302,top+24,"Invalid",9);
        Label(g,"TRK",354,top+24,10,Muted,true);
        if (fix.Speed >= 5 && fix.Track.HasValue) Label(g,TrueCourse(fix.Track.Value),425,top+24,13,TextColor,true,StringAlignment.Far);
        else if (fix.Speed < 5) Label(g,"—",425,top+24,13,Muted,false,StringAlignment.Far);
        else DataFlag(g,377,top+24,"Invalid",9);
        Label(g, String.Format(CultureInfo.InvariantCulture, "{0:F4}°   {1:F4}°", fix.Latitude, fix.Longitude),
            284, top + 39, 10, Muted);
    }

    private static void AnnunciatorRow(Graphics g, float center, float y, bool warning, string text)
    {
        float width;
        using (Font font = new Font("Bahnschrift", 15, FontStyle.Bold, GraphicsUnit.Pixel))
            width = g.MeasureString(text, font, PointF.Empty, StringFormat.GenericTypographic).Width + 22;
        width = Math.Max(86, width);
        Color ink = warning ? Color.White : Amber;
        Color surface = warning ? Color.FromArgb(166, 30, 38) : Background;
        Fill(g, surface, center - width / 2, y, width, 20);
        using (Pen edge = new Pen(warning ? Color.FromArgb(255, 118, 110) : Amber, 1))
            g.DrawRectangle(edge, center - width / 2, y, width, 20);
        Label(g, text, center, y + 10, 15, ink, true, StringAlignment.Center);
    }

    private static void Annunciations(Graphics g, RectangleF box, FlightCues cues)
    {
        bool warning = !String.IsNullOrEmpty(cues.Warnings);
        bool caution = !String.IsNullOrEmpty(cues.Cautions);
        float center = box.X + box.Width / 2;
        float row = box.Bottom - (warning && caution ? 49 : 26);
        if (warning) { AnnunciatorRow(g, center, row, true, cues.Warnings); row += 23; }
        if (caution) AnnunciatorRow(g, center, row, false, cues.Cautions);
    }

    private static void Guidance(Graphics g, RectangleF box, AttitudeReference reference, string notice)
    {
        bool active = reference.Step != AttitudeReference.FrontStep.Idle;
        if (!active && String.IsNullOrEmpty(notice)) return;
        float height = active ? 39 : 24;
        float y = box.Bottom - height - 4, x = box.X + 5, w = box.Width - 10;
        Fill(g, Color.FromArgb(239, Background), x, y, w, height);
        if (!active)
        {
            Label(g, notice, x + 8, y + 12, 12, Ice, true);
            return;
        }
        bool raise = reference.Step == AttitudeReference.FrontStep.Raise;
        string title = raise ? "1 / 2   Lift the front edge at least 15\u00b0" : "2 / 2   Lower the same edge back to level";
        string detail = reference.Diagonal ? "Keep both corners of the edge even."
            : raise ? "Raise the edge that will be the nose." : "Return to the starting position.";
        Label(g, title, x + 8, y + 11, 12, TextColor, true);
        Label(g, detail, x + 8, y + 26, 10, Muted);
        Label(g, reference.Lift.ToString("0.0", CultureInfo.InvariantCulture) + "\u00b0", x + w - 8,
            y + 12, 13, Ice, true, StringAlignment.Far);
        float fraction = Math.Max(0, Math.Min(1, reference.Lift / 15f));
        Fill(g, Divider, x, y + height - 2, w, 2);
        Fill(g, Ice, x, y + height - 2, w * (raise ? fraction : 1 - fraction), 2);
    }

    private static void TurnIndicator(Graphics g, RectangleF box, float? turn, float? digits, bool lowQuality, string unavailable)
    {
        if (!turn.HasValue) { box.Y += 12; box.Height -= 12; }
        InstrumentTile(g,box);
        float center = box.X+box.Width/2, y = box.Bottom-8;
        Color ink = lowQuality ? Amber : Ice;
        Label(g,"TURN",box.X+5,box.Top+9,9,Muted,true);
        if (!turn.HasValue) { DataFlag(g,box.Left+40,box.Top+9,unavailable,10); return; }
        string value = digits.Value.ToString("+0.0;-0.0;0.0",CultureInfo.InvariantCulture)+"°/s";
        Label(g,value,box.Right-5,box.Top+9,11,ink,true,StringAlignment.Far);
        Line(g,Divider,1,center-38,y,center+38,y);
        for (int i=-1;i<=1;i++) Line(g,Muted,1,center+26*i,y-3,center+26*i,y+3);
        float x = center + 26*Math.Max(-1.45f,Math.Min(1.45f,turn.Value/3));
        Triangle(g,ink,new PointF(x-3,y-6),new PointF(x+3,y-6),new PointF(x,y));
    }

    private static void SlipBall(Graphics g, float center, float y, float? slip, string unavailable)
    {
        using (var track = new GraphicsPath())
        {
            track.AddArc(center-24,y-4,8,8,90,180);
            track.AddArc(center+16,y-4,8,8,270,180);
            track.CloseFigure();
            using (var shade = new SolidBrush(Color.FromArgb(202,Background))) g.FillPath(shade,track);
            using (var rim = new Pen(Muted,.7f)) g.DrawPath(rim,track);
        }
        if (!slip.HasValue) { DataFlag(g,center-14,y,unavailable,8); return; }
        Line(g,Muted,.8f,center-4.5f,y-3,center-4.5f,y+3);
        Line(g,Muted,.8f,center+4.5f,y-3,center+4.5f,y+3);
        float x = center + 19*Math.Max(-1,Math.Min(1,slip.Value/.2f));
        using (var ink = new SolidBrush(TextColor)) g.FillEllipse(ink,x-3,y-3,6,6);
    }

    public static void Draw(Graphics g, Size size, BenchFrame frame, string port, string status, string hint,
        AttitudeReference reference, string notice, BenchFrame raw, long age, FlightCues cues, ReadoutMeans means,
        DirectTo route = null, float? slip = null, float? turn = null, float? turnDigits = null, FlightPreview preview = null, string callout = null, bool calloutWarning = false)
    {
        float scale = Scale(size);
        if (scale <= 0) return;
        float w = size.Width/scale, h = size.Height/scale;
        GraphicsState original = g.Save();
        g.ScaleTransform(scale, scale);
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
        RectangleF box = new RectangleF(0,0,w,h-47);
        float center = box.Left+box.Width/2, middle = box.Top+box.Height/2;
        if (frame != null || preview != null) Horizon(g,box,frame,cues,route,preview);
        else Fill(g,Surface,box.X,box.Y,box.Width,box.Height);
        if (frame == null)
        {
            Label(g,"ATT",center-5,middle-9,15,TextColor,true,StringAlignment.Far);
            DataFlag(g,center+3,middle-9,"Invalid",15);
            Label(g,preview == null ? hint : "LEVEL FLIGHT PREVIEW",center,middle+14,12,preview == null ? Muted : Amber,true,StringAlignment.Center);
        }
        // A soft full-width shade keeps heading legible against either sky or ground.
        RectangleF brow = new RectangleF(box.Left,box.Top,box.Width,37);
        using (var shade = new LinearGradientBrush(brow,Color.FromArgb(193,Background),
            Color.FromArgb(0,Background),LinearGradientMode.Vertical))
        {
            shade.WrapMode = WrapMode.TileFlipY;
            g.SmoothingMode = SmoothingMode.None;
            g.FillRectangle(shade,brow);
            g.SmoothingMode = SmoothingMode.AntiAlias;
        }
        float navTop = h-84;
        Color signal = frame == null ? Amber : Green;
        Fill(g,signal,12,box.Top+8,4,4);
        Label(g,status.ToUpperInvariant(),21,box.Top+10,10,signal,true);
        Label(g,preview == null ? port : "SIM  AIR / GPS",12,box.Top+23,9,preview == null ? Muted : Amber,preview != null);
        Navigation(g,new RectangleF(w-250,navTop,139,32),route);
        CompassRibbon(g,new RectangleF(center-128,box.Top+2,256,27),raw,age,reference);
        string motionState = frame != null && (!reference.Aligned || reference.Step != AttitudeReference.FrontStep.Idle)
            ? "Set Level and Front" : "Invalid";
        if (frame != null) SlipBall(g,center,box.Top+52+(box.Height-Math.Min(box.Height,box.Width*.68f))/2,slip,motionState);

        BenchFrame air = preview == null ? raw : preview.Air;
        long airAge = preview == null ? age : 0;
        AirReading ias = air == null ? null : air.Ias;
        AirReading pa = air == null ? null : air.PressureAltitude;
        AirReading altitude = pa ?? (air == null ? null : air.Msl);
        bool legacyMsl = pa == null && altitude != null && AirReading.Status(altitude,airAge) != "Not configured";
        bool linkLost = frame == null && (status == "Signal lost" || status == "Disconnected" || status == "IMU unavailable");
        string missingState = linkLost ? "Disconnected" : "No feed";
        float tapeTop = box.Top+35, tapeBottom = box.Bottom-46;
        const float margin = 6, tapeWidth = 65;
        AirTape(g,new RectangleF(margin,tapeTop,tapeWidth,tapeBottom-tapeTop),ias,airAge,true,false,missingState,cues.Profile);
        AirTape(g,new RectangleF(w-margin-tapeWidth,tapeTop,tapeWidth,tapeBottom-tapeTop),altitude,airAge,false,legacyMsl,missingState,cues.Profile);
        LaserAltitude(g,new RectangleF(w-margin-tapeWidth,tapeBottom+3,tapeWidth,40),air == null ? null : air.Agl,airAge,missingState);
        TurnIndicator(g,new RectangleF(margin,box.Bottom-35,92,32),turn,turnDigits ?? turn,raw != null && raw.Gyro != null && raw.Gyro.Quality < 2,motionState);
        RectangleF messages = RectangleF.FromLTRB(box.Left+101,box.Top,box.Right-101,route != null && route.Selected ? navTop-1 : box.Bottom-4);
        if (!String.IsNullOrEmpty(callout))
        {
            AnnunciatorRow(g,center,messages.Bottom-24,calloutWarning,callout);
            messages.Height -= 25;
        }
        if (frame != null)
        {
            if (reference.Step == AttitudeReference.FrontStep.Idle &&
                (!String.IsNullOrEmpty(cues.Warnings) || !String.IsNullOrEmpty(cues.Cautions)))
                Annunciations(g,messages,cues);
            else Guidance(g,messages,reference,notice.Length == 0 && !reference.Aligned
                ? "Settings  ›  Level and Front" : notice);
        }
        float top = h - 47;
        Fill(g, Surface, -1, top, w+2, h-top+1);
        Line(g, Divider, .8f, 0, top, w, top);
        float extra = w-480;
        Line(g, Divider, .8f, w-205, top + 5, w-205, top + 42);
        float cell = (w-205)/4;
        Readout(g,10,top,"ROLL",frame == null ? (float?)null : means.Roll ?? frame.Roll,"°");
        Readout(g,10+cell,top,"PITCH",frame == null ? (float?)null : means.Pitch ?? frame.Pitch,"°");
        Readout(g,10+2*cell,top,"REL YAW",frame == null ? (float?)null : means.Yaw ?? frame.Yaw,"°");
        float? liveLoad = reference.LoadG(raw,age);
        Readout(g,10+3*cell,top,reference.NormalSet ? "NORMAL G" : "SENSOR Z",
            liveLoad.HasValue ? means.Load ?? liveLoad : null," g");
        g.TranslateTransform(extra,0);
        GpsReadout(g,top,air == null ? null : air.Gps,airAge,missingState,preview != null);
        g.Restore(original);
    }
}
