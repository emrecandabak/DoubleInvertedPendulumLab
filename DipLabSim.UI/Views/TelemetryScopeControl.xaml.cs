using System;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using DipLabSim.Core;
using ScottPlot;
using ScottPlot.Plottables;
using ScottPlot.WPF;
using SkiaSharp;

namespace DipLabSim.UI.Views;

public enum ScopeChannel
{
    Cart,
    Angles,
    Control
}

public partial class TelemetryScopeControl : UserControl
{
    private const double TimeWindowSeconds = 10.0;
    private const double ZoomFactor = 1.5;
    private const double MinHalfSpan = 1e-4;
    private const double MaxHalfSpan = 1e4;

    private DataLogger? _loggerCart;
    private DataLogger? _loggerTheta1;
    private DataLogger? _loggerTheta2;
    private DataLogger? _loggerControl;
    private DataLogger? _loggerDisturbance;
    private ScopeAxisController? _cartAxis;
    private ScopeAxisController? _anglesAxis;
    private ScopeAxisController? _controlAxis;
    private double _lastSampleTime = -1;
    private int _sampleCount;

    private readonly ScottPlot.Color _bgDark = ScottPlot.Color.FromHex("#12131C");
    private readonly ScottPlot.Color _dataBgDark = ScottPlot.Color.FromHex("#0E0F17");
    private readonly ScottPlot.Color _axisColor = ScottPlot.Color.FromHex("#7080A0");
    private readonly ScottPlot.Color _gridColor = ScottPlot.Color.FromHex("#1C2030");

    private readonly ScottPlot.Color _cyanColor = ScottPlot.Color.FromHex("#00D2FF");
    private readonly ScottPlot.Color _amberColor = ScottPlot.Color.FromHex("#FF9E00");
    private readonly ScottPlot.Color _magentaColor = ScottPlot.Color.FromHex("#FF2A85");
    private readonly ScottPlot.Color _blueColor = ScottPlot.Color.FromHex("#38BDF8");

    private double _lastRenderTime = 0;

    public TelemetryScopeControl()
    {
        InitializeComponent();
        InitializePlots();
    }

    private void InitializePlots()
    {
        var autoButtonStyle = (Style)FindResource("ScopeAutoButton");
        var autoButtonActiveStyle = (Style)FindResource("ScopeAutoButtonActive");

        // 1. Cart Plot: x(t)
        ConfigurePlotBase(CartPlot.Plot, "CART POSITION: x(t) [m]");
        _loggerCart = CartPlot.Plot.Add.DataLogger();
        _loggerCart.Color = _blueColor;
        _loggerCart.LineWidth = 2f;
        _loggerCart.LegendText = "Cart x";
        _loggerCart.ViewSlide(TimeWindowSeconds);
        CartPlot.Plot.Axes.SetLimitsX(0, TimeWindowSeconds);
        CartPlot.Plot.Axes.SetLimitsY(-2.5, 2.5);
        _cartAxis = new ScopeAxisController(
            CartPlot, _loggerCart, null, CartAutoYButton,
            autoButtonStyle, autoButtonActiveStyle,
            defaultMinY: -2.5, defaultMaxY: 2.5, autoScaleEveryFrame: true);

        // 2. Angles Plot: theta1(t) & theta2(t)
        ConfigurePlotBase(AnglesPlot.Plot, "PENDULUM ANGLES: θ₁(t), θ₂(t) [rad]");
        _loggerTheta1 = AnglesPlot.Plot.Add.DataLogger();
        _loggerTheta1.Color = _cyanColor;
        _loggerTheta1.LineWidth = 2f;
        _loggerTheta1.LegendText = "Link 1 θ₁";
        _loggerTheta1.ViewSlide(TimeWindowSeconds);

        _loggerTheta2 = AnglesPlot.Plot.Add.DataLogger();
        _loggerTheta2.Color = _amberColor;
        _loggerTheta2.LineWidth = 2f;
        _loggerTheta2.LegendText = "Link 2 θ₂";
        _loggerTheta2.ViewSlide(TimeWindowSeconds);
        AnglesPlot.Plot.Axes.SetLimitsX(0, TimeWindowSeconds);
        AnglesPlot.Plot.Axes.SetLimitsY(-Math.PI, Math.PI);
        _anglesAxis = new ScopeAxisController(
            AnglesPlot, _loggerTheta1, _loggerTheta2, AnglesAutoYButton,
            autoButtonStyle, autoButtonActiveStyle,
            defaultMinY: -Math.PI, defaultMaxY: Math.PI, autoScaleEveryFrame: true);

        // 3. Control Force Plot: u(t)
        ConfigurePlotBase(ControlPlot.Plot, "CART INPUT / LINK DISTURBANCE [N]");
        _loggerControl = ControlPlot.Plot.Add.DataLogger();
        _loggerControl.Color = _magentaColor;
        _loggerControl.LineWidth = 2f;
        _loggerControl.LegendText = "Control u";
        _loggerControl.ViewSlide(TimeWindowSeconds);
        _loggerDisturbance = ControlPlot.Plot.Add.DataLogger();
        _loggerDisturbance.Color = _amberColor;
        _loggerDisturbance.LegendText = "Link disturbance";
        _loggerDisturbance.ViewSlide(TimeWindowSeconds);
        ControlPlot.Plot.Axes.SetLimitsX(0, TimeWindowSeconds);
        ControlPlot.Plot.Axes.SetLimitsY(-30.0, 30.0);
        _controlAxis = new ScopeAxisController(
            ControlPlot, _loggerControl, _loggerDisturbance, ControlAutoYButton,
            autoButtonStyle, autoButtonActiveStyle,
            defaultMinY: -30.0, defaultMaxY: 30.0, autoScaleEveryFrame: false);

        // Refresh initially
        CartPlot.Refresh();
        AnglesPlot.Refresh();
        ControlPlot.Refresh();
    }

    private void ConfigurePlotBase(Plot plot, string title)
    {
        plot.FigureBackground.Color = _bgDark;
        plot.DataBackground.Color = _dataBgDark;

        plot.Axes.Color(_axisColor);
        plot.Grid.MajorLineColor = _gridColor;

        plot.Title(title);
        plot.Axes.Title.Label.FontSize = 12f;
        plot.Axes.Title.Label.Bold = true;
        plot.Axes.Title.Label.ForeColor = ScottPlot.Color.FromHex("#C0D0E8");

        plot.ShowLegend(Alignment.UpperRight);
        plot.Legend.BackgroundColor = ScottPlot.Color.FromHex("#9012131C");
        plot.Legend.FontColor = ScottPlot.Color.FromHex("#C0D0E8");
        plot.Legend.FontSize = 10f;
    }

    public void ZoomInY(ScopeChannel channel) => GetAxisController(channel).ScaleY(1.0 / ZoomFactor, _lastSampleTime);
    public void ZoomOutY(ScopeChannel channel) => GetAxisController(channel).ScaleY(ZoomFactor, _lastSampleTime);
    public void ResetAutoY(ScopeChannel channel) => GetAxisController(channel).ResetAutoY(_sampleCount > 0, _lastSampleTime);
    public bool IsAutoScaleY(ScopeChannel channel) => GetAxisController(channel).IsAutoY;
    public (double Bottom, double Top) GetYLimits(ScopeChannel channel) => GetAxisController(channel).GetYLimits();

    public byte[] RenderChartsPng(int width = 1200, int panelHeight = 360)
    {
        if (width <= 0) throw new ArgumentOutOfRangeException(nameof(width));
        if (panelHeight <= 0) throw new ArgumentOutOfRangeException(nameof(panelHeight));

        const int separatorHeight = 2;
        int totalHeight = panelHeight * 3 + separatorHeight * 2;

        byte[] cartBytes = CartPlot.Plot.GetImageBytes(width, panelHeight, ScottPlot.ImageFormat.Png);
        byte[] anglesBytes = AnglesPlot.Plot.GetImageBytes(width, panelHeight, ScottPlot.ImageFormat.Png);
        byte[] controlBytes = ControlPlot.Plot.GetImageBytes(width, panelHeight, ScottPlot.ImageFormat.Png);

        using var cartImg = SKImage.FromEncodedData(cartBytes);
        using var anglesImg = SKImage.FromEncodedData(anglesBytes);
        using var controlImg = SKImage.FromEncodedData(controlBytes);

        using var surface = SKSurface.Create(new SKImageInfo(width, totalHeight));
        var canvas = surface.Canvas;
        canvas.Clear(SKColor.Parse("#12131C"));

        using var separatorPaint = new SKPaint { Color = SKColor.Parse("#232738"), Style = SKPaintStyle.Fill };

        canvas.DrawImage(cartImg, 0, 0);
        canvas.DrawRect(0, panelHeight, width, separatorHeight, separatorPaint);

        int anglesY = panelHeight + separatorHeight;
        canvas.DrawImage(anglesImg, 0, anglesY);
        canvas.DrawRect(0, anglesY + panelHeight, width, separatorHeight, separatorPaint);

        int controlY = anglesY + panelHeight + separatorHeight;
        canvas.DrawImage(controlImg, 0, controlY);

        using var snapshot = surface.Snapshot();
        using var encoded = snapshot.Encode(SKEncodedImageFormat.Png, 100);
        return encoded.ToArray();
    }

    public void ExportPng(string filePath, int width = 1200, int panelHeight = 360)
    {
        if (string.IsNullOrWhiteSpace(filePath))
            throw new ArgumentException("File path is required.", nameof(filePath));

        File.WriteAllBytes(filePath, RenderChartsPng(width, panelHeight));
    }

    public void AddFrame(in SimulationFrame frame)
    {
        double t = frame.State.Time;
        // DataLogger requires monotone X. Reset/configuration/manual edits may repeat t.
        if (t < _lastSampleTime || _sampleCount >= 36000) ClearData();
        if (t <= _lastSampleTime) return;
        _lastSampleTime = t;
        _sampleCount++;
        _loggerCart?.Add(t, frame.State.X);
        _loggerTheta1?.Add(t, frame.State.Theta1);
        _loggerTheta2?.Add(t, frame.State.Theta2);
        _loggerControl?.Add(t, frame.ControlForceU);
        _loggerDisturbance?.Add(t, frame.DisturbanceForce);

        _cartAxis?.UpdateForFrame(t);
        _anglesAxis?.UpdateForFrame(t);
        _controlAxis?.UpdateForFrame(t);

        // Throttle UI refreshes to ~30-60 Hz max
        if (t - _lastRenderTime >= 0.025 || t < _lastRenderTime)
        {
            _lastRenderTime = t;
            CartPlot.Refresh();
            AnglesPlot.Refresh();
            ControlPlot.Refresh();
        }
    }

    public void ClearData()
    {
        _loggerCart?.Clear();
        _loggerTheta1?.Clear();
        _loggerTheta2?.Clear();
        _loggerControl?.Clear();
        _loggerDisturbance?.Clear();
        _lastRenderTime = 0;
        _lastSampleTime = -1;
        _sampleCount = 0;

        _cartAxis?.OnCleared();
        _anglesAxis?.OnCleared();
        _controlAxis?.OnCleared();

        CartPlot.Refresh();
        AnglesPlot.Refresh();
        ControlPlot.Refresh();
    }

    private ScopeAxisController GetAxisController(ScopeChannel channel) => channel switch
    {
        ScopeChannel.Cart => _cartAxis ?? throw new InvalidOperationException("Scope not initialized."),
        ScopeChannel.Angles => _anglesAxis ?? throw new InvalidOperationException("Scope not initialized."),
        ScopeChannel.Control => _controlAxis ?? throw new InvalidOperationException("Scope not initialized."),
        _ => throw new ArgumentOutOfRangeException(nameof(channel))
    };

    private void OnCartZoomInClick(object sender, RoutedEventArgs e) => ZoomInY(ScopeChannel.Cart);
    private void OnCartZoomOutClick(object sender, RoutedEventArgs e) => ZoomOutY(ScopeChannel.Cart);
    private void OnCartAutoYClick(object sender, RoutedEventArgs e) => ResetAutoY(ScopeChannel.Cart);

    private void OnAnglesZoomInClick(object sender, RoutedEventArgs e) => ZoomInY(ScopeChannel.Angles);
    private void OnAnglesZoomOutClick(object sender, RoutedEventArgs e) => ZoomOutY(ScopeChannel.Angles);
    private void OnAnglesAutoYClick(object sender, RoutedEventArgs e) => ResetAutoY(ScopeChannel.Angles);

    private void OnControlZoomInClick(object sender, RoutedEventArgs e) => ZoomInY(ScopeChannel.Control);
    private void OnControlZoomOutClick(object sender, RoutedEventArgs e) => ZoomOutY(ScopeChannel.Control);
    private void OnControlAutoYClick(object sender, RoutedEventArgs e) => ResetAutoY(ScopeChannel.Control);

    private void OnCartZoomStripMouseWheel(object sender, MouseWheelEventArgs e) => HandleYWheelZoom(ScopeChannel.Cart, e);
    private void OnAnglesZoomStripMouseWheel(object sender, MouseWheelEventArgs e) => HandleYWheelZoom(ScopeChannel.Angles, e);
    private void OnControlZoomStripMouseWheel(object sender, MouseWheelEventArgs e) => HandleYWheelZoom(ScopeChannel.Control, e);

    private void OnCartPlotPreviewMouseWheel(object sender, MouseWheelEventArgs e) => HandlePlotShiftWheelZoom(ScopeChannel.Cart, e);
    private void OnAnglesPlotPreviewMouseWheel(object sender, MouseWheelEventArgs e) => HandlePlotShiftWheelZoom(ScopeChannel.Angles, e);
    private void OnControlPlotPreviewMouseWheel(object sender, MouseWheelEventArgs e) => HandlePlotShiftWheelZoom(ScopeChannel.Control, e);

    private void HandlePlotShiftWheelZoom(ScopeChannel channel, MouseWheelEventArgs e)
    {
        if (Keyboard.Modifiers != ModifierKeys.Shift) return;
        HandleYWheelZoom(channel, e);
    }

    private void HandleYWheelZoom(ScopeChannel channel, MouseWheelEventArgs e)
    {
        if (e.Delta > 0) ZoomInY(channel);
        else if (e.Delta < 0) ZoomOutY(channel);
        e.Handled = true;
    }

    private sealed class ScopeAxisController
    {
        private readonly WpfPlot _plotControl;
        private readonly DataLogger _primaryLogger;
        private readonly DataLogger? _secondaryLogger;
        private readonly Button _autoButton;
        private readonly Style _inactiveStyle;
        private readonly Style _activeStyle;
        private readonly double _defaultMinY;
        private readonly double _defaultMaxY;
        private readonly bool _autoScaleEveryFrame;

        private bool _isAutoY = true;
        private double _manualMinY;
        private double _manualMaxY;

        public bool IsAutoY => _isAutoY;

        public ScopeAxisController(
            WpfPlot plotControl,
            DataLogger primaryLogger,
            DataLogger? secondaryLogger,
            Button autoButton,
            Style inactiveStyle,
            Style activeStyle,
            double defaultMinY,
            double defaultMaxY,
            bool autoScaleEveryFrame)
        {
            _plotControl = plotControl;
            _primaryLogger = primaryLogger;
            _secondaryLogger = secondaryLogger;
            _autoButton = autoButton;
            _inactiveStyle = inactiveStyle;
            _activeStyle = activeStyle;
            _defaultMinY = defaultMinY;
            _defaultMaxY = defaultMaxY;
            _autoScaleEveryFrame = autoScaleEveryFrame;
            _manualMinY = defaultMinY;
            _manualMaxY = defaultMaxY;
            UpdateAutoButtonVisual();
        }

        public (double Bottom, double Top) GetYLimits()
        {
            if (!_isAutoY) return (_manualMinY, _manualMaxY);
            var limits = _plotControl.Plot.Axes.GetLimits();
            return (limits.Bottom, limits.Top);
        }

        public void ScaleY(double spanScale, double lastSampleTime)
        {
            var limits = _plotControl.Plot.Axes.GetLimits();
            double bottom = _isAutoY ? limits.Bottom : _manualMinY;
            double top = _isAutoY ? limits.Top : _manualMaxY;
            if (!double.IsFinite(bottom) || !double.IsFinite(top) || top <= bottom)
            {
                bottom = _defaultMinY;
                top = _defaultMaxY;
            }

            double center = 0.5 * (bottom + top);
            double halfSpan = Math.Clamp(0.5 * (top - bottom) * spanScale, MinHalfSpan, MaxHalfSpan);
            _manualMinY = center - halfSpan;
            _manualMaxY = center + halfSpan;

            if (_isAutoY)
            {
                _isAutoY = false;
                SetLoggersManageAxisLimits(false);
                UpdateAutoButtonVisual();
            }

            ApplySlidingX(lastSampleTime);
            _plotControl.Plot.Axes.SetLimitsY(_manualMinY, _manualMaxY);
            _plotControl.Refresh();
        }

        public void ResetAutoY(bool hasSamples, double lastSampleTime)
        {
            _isAutoY = true;
            SetLoggersManageAxisLimits(true);
            UpdateAutoButtonVisual();

            if (!hasSamples)
            {
                _plotControl.Plot.Axes.SetLimitsX(0, TimeWindowSeconds);
                _plotControl.Plot.Axes.SetLimitsY(_defaultMinY, _defaultMaxY);
            }
            else if (_autoScaleEveryFrame)
            {
                ApplySlidingX(lastSampleTime);
                _plotControl.Plot.Axes.AutoScaleY();
            }
            else
            {
                ApplySlidingX(lastSampleTime);
                double minY = _defaultMinY;
                double maxY = _defaultMaxY;
                ExpandWithLogger(ref minY, ref maxY, _primaryLogger);
                if (_secondaryLogger != null) ExpandWithLogger(ref minY, ref maxY, _secondaryLogger);
                _plotControl.Plot.Axes.SetLimitsY(minY, maxY);
            }

            _plotControl.Refresh();
        }

        public void UpdateForFrame(double t)
        {
            if (_isAutoY)
            {
                if (_autoScaleEveryFrame)
                    _plotControl.Plot.Axes.AutoScaleY();
                return;
            }

            ApplySlidingX(t);
            _plotControl.Plot.Axes.SetLimitsY(_manualMinY, _manualMaxY);
        }

        public void OnCleared()
        {
            _plotControl.Plot.Axes.SetLimitsX(0, TimeWindowSeconds);
            if (_isAutoY)
                _plotControl.Plot.Axes.SetLimitsY(_defaultMinY, _defaultMaxY);
            else
                _plotControl.Plot.Axes.SetLimitsY(_manualMinY, _manualMaxY);
        }

        private void ApplySlidingX(double lastSampleTime)
        {
            double xMax = lastSampleTime > TimeWindowSeconds ? lastSampleTime : TimeWindowSeconds;
            _plotControl.Plot.Axes.SetLimitsX(xMax - TimeWindowSeconds, xMax);
        }

        private void SetLoggersManageAxisLimits(bool manage)
        {
            _primaryLogger.ManageAxisLimits = manage;
            if (_secondaryLogger != null) _secondaryLogger.ManageAxisLimits = manage;
        }

        private void UpdateAutoButtonVisual()
        {
            _autoButton.Style = _isAutoY ? _activeStyle : _inactiveStyle;
        }

        private static void ExpandWithLogger(ref double minY, ref double maxY, DataLogger logger)
        {
            var dataLimits = logger.GetAxisLimits();
            if (!double.IsFinite(dataLimits.Bottom) || !double.IsFinite(dataLimits.Top)) return;
            if (dataLimits.Bottom < minY) minY = dataLimits.Bottom;
            if (dataLimits.Top > maxY) maxY = dataLimits.Top;
        }
    }
}
