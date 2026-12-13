using System.Globalization;

namespace DipLabSim.UI.Views;

/// <summary>
/// Number texts drawn on the rig. They always use a decimal point, whatever the language
/// setting of the operating system (DLS.I.8): a Turkish system would otherwise show "30,49 s".
/// </summary>
public static class HudText
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static string Time(double t) => string.Create(Inv, $"{t:F2} s");

    public static string CartPosition(double x) => string.Create(Inv, $"{x:+0.000;-0.000; 0.000} m");

    public static string Angle(double theta)
    {
        double deg = theta * 180.0 / Math.PI;
        return string.Create(Inv, $"{theta:+0.00;-0.00; 0.00} rad ({deg:+0.0;-0.0; 0.0}°)");
    }

    public static string Force(double u) => string.Create(Inv, $"{u:+0.00;-0.00; 0.00} N");

    public static string TrackMark(double metres) => string.Create(Inv, $"{metres:0.0}m");

    public static string Geometry(double l1, double l2) => string.Create(Inv, $"{l1:F2} m , {l2:F2} m");

    public static string LyapunovRatio(double ratio, double alpha) => double.IsFinite(ratio)
        ? (ratio < 100.0
            ? string.Create(Inv, $"{ratio:F2}  (gate < {alpha:F1})")
            : string.Create(Inv, $"{ratio:F0}  (gate < {alpha:F1})"))
        : string.Create(Inv, $"∞  (gate < {alpha:F1})");
}
