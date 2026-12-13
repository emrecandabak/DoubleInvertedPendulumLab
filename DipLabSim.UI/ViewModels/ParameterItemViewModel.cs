using System;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DipLabSim.Core;

namespace DipLabSim.UI.ViewModels;

public sealed partial class ParameterItemViewModel : ObservableObject
{
    private readonly IConfigurableComponent _plant;
    private readonly ParameterDescriptor _descriptor;
    private double _currentValue;
    private string? _validationError;

    public string Key => _descriptor.Key;
    public string DisplayName => _descriptor.DisplayName;
    public string Symbol => _descriptor.Symbol;
    public string Unit => _descriptor.Unit;
    public string Category => _descriptor.Category;
    public double MinValue => _descriptor.MinValue;
    public double MaxValue => Key switch
    {
        "l1" => Math.Min(_descriptor.MaxValue, _plant.GetParameter("L1")),
        "l2" => Math.Min(_descriptor.MaxValue, _plant.GetParameter("L2")),
        _ => _descriptor.MaxValue
    };
    public double Step => _descriptor.Step;
    public double DefaultValue => _descriptor.DefaultValue;

    public string? Help => _descriptor.Help;
    public bool HasHelp => !string.IsNullOrWhiteSpace(_descriptor.Help);
    public string? ValidationError => _validationError;
    public bool HasValidationError => !string.IsNullOrEmpty(_validationError);

    /// <summary>Text of the "?" badge: the explanation plus the allowed range and default value.</summary>
    public string HelpToolTip
    {
        get
        {
            string unit = string.IsNullOrWhiteSpace(Unit) ? "" : " " + Unit;
            string range = string.Format(CultureInfo.InvariantCulture,
                "Range: {0:0.######} – {1:0.######}{2}   ·   Default: {3:0.######}{2}",
                MinValue, MaxValue, unit, _descriptor.DefaultValue);
            return $"{HeaderLabel}\n\n{_descriptor.Help}\n\n{range}";
        }
    }

    public string HeaderLabel => string.IsNullOrWhiteSpace(_descriptor.Unit)
        ? $"{_descriptor.DisplayName} ({_descriptor.Symbol})"
        : $"{_descriptor.DisplayName} ({_descriptor.Symbol}) [{_descriptor.Unit}]";

    public double Value
    {
        get => _currentValue;
        set
        {
            if (!double.IsFinite(value)) return;
            var clamped = Math.Clamp(value, MinValue, MaxValue);
            ClearValidationError();
            if (Math.Abs(_currentValue - clamped) > 1e-9)
            {
                _currentValue = clamped;
                _plant.SetParameter(Key, clamped);
                OnPropertyChanged();
                OnPropertyChanged(nameof(ValueString));
            }
        }
    }

    public string ValueString
    {
        get => _currentValue.ToString("0.####", CultureInfo.InvariantCulture);
        set
        {
            if (string.IsNullOrWhiteSpace(value))
            {
                SetValidationError("Enter a finite number.");
                return;
            }
            string normalized = value.Trim().Replace(',', '.');
            if (!double.TryParse(normalized, NumberStyles.Float, CultureInfo.InvariantCulture, out var parsed)
                || !double.IsFinite(parsed))
            {
                SetValidationError("Enter a finite number.");
                return;
            }
            if (parsed < MinValue - 1e-12 || parsed > MaxValue + 1e-12)
            {
                if ((Key == "l1" || Key == "l2") && parsed > MaxValue + 1e-12)
                {
                    string linkKey = Key == "l1" ? "L1" : "L2";
                    SetValidationError(string.Create(CultureInfo.InvariantCulture,
                        $"Cannot exceed link length {linkKey} ({MaxValue:0.######} m)."));
                }
                else
                {
                    string unit = string.IsNullOrWhiteSpace(Unit) ? "" : " " + Unit;
                    SetValidationError(string.Create(CultureInfo.InvariantCulture,
                        $"Must be in [{MinValue:0.######}, {MaxValue:0.######}]{unit}."));
                }
                return;
            }
            ClearValidationError();
            Value = parsed;
        }
    }

    private void SetValidationError(string message)
    {
        if (_validationError == message) return;
        _validationError = message;
        OnPropertyChanged(nameof(ValidationError));
        OnPropertyChanged(nameof(HasValidationError));
    }

    private void ClearValidationError()
    {
        if (_validationError is null) return;
        _validationError = null;
        OnPropertyChanged(nameof(ValidationError));
        OnPropertyChanged(nameof(HasValidationError));
    }

    public ParameterItemViewModel(IConfigurableComponent plant, ParameterDescriptor descriptor)
    {
        _plant = plant;
        _descriptor = descriptor;
        _currentValue = plant.GetParameter(descriptor.Key);
    }

    public void RefreshFromPlant()
    {
        ClearValidationError();
        OnPropertyChanged(nameof(MaxValue));
        OnPropertyChanged(nameof(HelpToolTip));
        var plantVal = _plant.GetParameter(Key);
        if (Math.Abs(_currentValue - plantVal) > 1e-9)
        {
            _currentValue = plantVal;
            OnPropertyChanged(nameof(Value));
            OnPropertyChanged(nameof(ValueString));
        }
    }

    [RelayCommand]
    private void ResetToDefault()
    {
        Value = DefaultValue;
    }
}
