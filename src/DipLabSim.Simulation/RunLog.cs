using System.Globalization;
using System.IO;

namespace DipLabSim.Simulation;

/// <summary>One logged sample of a run, in SI units.</summary>
public readonly record struct RunLogSample(
    double Time,
    double X,
    double Theta1,
    double Theta2,
    double Dx,
    double DTheta1,
    double DTheta2,
    double ControlForceU,
    double DisturbanceForce);

/// <summary>
/// The log of one run, bounded however long the run lasts (DLS.P.9, DLS.IT.22). It keeps every
/// sample until it holds <see cref="Capacity"/> samples, then drops every second one and from then
/// on keeps only every second sample offered, and so on. The kept samples therefore stay evenly
/// spaced over the whole run, and the memory never exceeds <see cref="Capacity"/> samples.
/// Not thread-safe: the physics thread writes it, and it is read only while the run is paused.
/// Kept identical in DipLabSim.Engine and DipLabSim.Simulation.
/// </summary>
public sealed class RunLog
{
    /// <summary>Default size limit; DLS-TST IT.22 allows at most 1 000 000 samples per signal.</summary>
    public const int DefaultCapacity = 500_000;

    private const int InitialLength = 4096;
    private RunLogSample[] _items;
    private int _count;
    private long _offered;
    private long _stride = 1;

    public RunLog(int capacity = DefaultCapacity)
    {
        if (capacity < 2 || capacity % 2 != 0)
            throw new ArgumentOutOfRangeException(nameof(capacity), "The capacity must be an even number of at least 2.");
        Capacity = capacity;
        _items = new RunLogSample[Math.Min(capacity, InitialLength)];
    }

    /// <summary>Most samples the log ever holds.</summary>
    public int Capacity { get; }

    /// <summary>Samples held now.</summary>
    public int Count => _count;

    /// <summary>Samples offered since the last <see cref="Clear"/>.</summary>
    public long Offered => _offered;

    /// <summary>One sample is kept for every <see cref="Stride"/> samples offered (1, 2, 4, ...).</summary>
    public long Stride => _stride;

    public RunLogSample this[int index] =>
        (uint)index < (uint)_count ? _items[index] : throw new ArgumentOutOfRangeException(nameof(index));

    public void Add(in RunLogSample sample)
    {
        long index = _offered++;
        if (index % _stride != 0) return;

        if (_count == _items.Length)
        {
            if (_count < Capacity)
            {
                Array.Resize(ref _items, (int)Math.Min(Capacity, 2L * _items.Length));
            }
            else
            {
                // Keep positions 0, 2, 4, ...: offered indices that are multiples of 2 * stride.
                int half = _count / 2;
                for (int k = 0; k < half; k++) _items[k] = _items[2 * k];
                _count = half;
                _stride *= 2;
                // The sample being added has index Capacity * oldStride, a multiple of the new stride.
            }
        }
        _items[_count++] = sample;
    }

    public void Clear()
    {
        _count = 0;
        _offered = 0;
        _stride = 1;
    }

    public RunLogSample[] ToArray() => _items.AsSpan(0, _count).ToArray();

    /// <summary>SI-unit CSV header line (DLS.F.36, I.11, AT.16).</summary>
    public const string CsvHeader =
        "time_s,x_m,theta1_rad,theta2_rad,dx_m_s,dtheta1_rad_s,dtheta2_rad_s,control_u_N,disturbance_N";

    /// <summary>Writes the logged run in SI units with invariant decimal points (DLS.F.36, I.8, I.11).</summary>
    public void WriteCsv(TextWriter writer)
    {
        ArgumentNullException.ThrowIfNull(writer);
        writer.WriteLine(CsvHeader);
        var inv = CultureInfo.InvariantCulture;
        for (int i = 0; i < _count; i++)
        {
            ref readonly var s = ref _items[i];
            writer.Write(s.Time.ToString("0.0#####", inv));
            writer.Write(',');
            writer.Write(s.X.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.Theta1.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.Theta2.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.Dx.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.DTheta1.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.DTheta2.ToString("G12", inv));
            writer.Write(',');
            writer.Write(s.ControlForceU.ToString("G12", inv));
            writer.Write(',');
            writer.WriteLine(s.DisturbanceForce.ToString("G12", inv));
        }
    }

    /// <summary>Returns the full logged run as a culture-invariant SI-unit CSV string (DLS.F.36, AT.16).</summary>
    public string ToCsv()
    {
        using var sw = new StringWriter(CultureInfo.InvariantCulture);
        WriteCsv(sw);
        return sw.ToString();
    }
}
