using System;
using System.IO;
using System.Windows;
using DipLabSim.Core;
using DipLabSim.UI.ViewModels;
using Microsoft.Win32;

namespace DipLabSim.UI;

/// <summary>
/// Interaction logic for MainWindow.xaml
/// </summary>
public partial class MainWindow : Window
{
    private MainViewModel? _viewModel;

    public MainWindow()
    {
        InitializeComponent();

        Loaded += OnMainWindowLoaded;
        Closed += OnMainWindowClosed;
    }

    private void OnMainWindowLoaded(object sender, RoutedEventArgs e)
    {
        if (DataContext is MainViewModel vm)
        {
            _viewModel = vm;
            _viewModel.PreviewService.FrameAvailable += OnSimulationFrameAvailable;
        }
    }

    private void OnMainWindowClosed(object? sender, EventArgs e)
    {
        if (_viewModel != null)
        {
            _viewModel.PreviewService.FrameAvailable -= OnSimulationFrameAvailable;
            _viewModel.Dispose();
        }
    }

    private void OnSimulationFrameAvailable(SimulationFrame frame)
    {
        // Deliver frame to ScottPlot scope
        //Hello
        TelemetryScope.AddFrame(in frame);
    }

    private void PendulumCanvas_Loaded(object sender, RoutedEventArgs e)
    {

    }

    private void OnExportChartsClick(object sender, RoutedEventArgs e)
    {
        byte[] pngBytes;
        try
        {
            pngBytes = TelemetryScope.RenderChartsPng();
        }
        catch (Exception ex)
        {
            if (_viewModel != null) _viewModel.StatusMessage = $"PNG export failed: {ex.Message}";
            MessageBox.Show(this, ex.Message, "Export PNG Failed", MessageBoxButton.OK, MessageBoxImage.Error);
            return;
        }

        var dialog = new SaveFileDialog
        {
            Title = "Export Telemetry Charts as PNG",
            Filter = "PNG Image (*.png)|*.png",
            DefaultExt = ".png",
            AddExtension = true,
            FileName = $"DipLabSim_Charts_{DateTime.Now:yyyyMMdd_HHmmss}.png"
        };

        if (dialog.ShowDialog(this) != true) return;

        try
        {
            File.WriteAllBytes(dialog.FileName, pngBytes);
            if (_viewModel != null)
                _viewModel.StatusMessage = $"Exported charts to {Path.GetFileName(dialog.FileName)}";
        }
        catch (Exception ex)
        {
            if (_viewModel != null) _viewModel.StatusMessage = $"PNG export failed: {ex.Message}";
            MessageBox.Show(this, ex.Message, "Export PNG Failed", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }
}