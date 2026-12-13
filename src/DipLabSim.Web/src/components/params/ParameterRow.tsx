import { useEffect, useState } from 'react';
import type { ParameterDescriptor } from '../../types/lab';
import { HelpBadge } from './HelpBadge';

interface ParameterRowProps {
  descriptor: ParameterDescriptor;
  value: number;
  maxOverride?: number;
  disabled: boolean;
  onChange: (key: string, nextValue: number) => void;
}

function decimalsForStep(step: number): number {
  if (step >= 1) return 1;
  if (step >= 0.1) return 2;
  if (step >= 0.01) return 3;
  if (step >= 0.001) return 4;
  return 6;
}

export function ParameterRow({
  descriptor,
  value,
  maxOverride,
  disabled,
  onChange,
}: ParameterRowProps) {
  const effectiveMax = maxOverride !== undefined ? Math.min(descriptor.maxValue, maxOverride) : descriptor.maxValue;
  const decimals = decimalsForStep(descriptor.step);
  const [draft, setDraft] = useState<string>(() => value.toFixed(decimals));

  useEffect(() => {
    setDraft(Number.isFinite(value) ? Number(value.toFixed(6)).toString() : '0');
  }, [value]);

  const unitSuffix = descriptor.unit ? ` [${descriptor.unit}]` : '';
  const symbolPart = descriptor.symbol ? ` (${descriptor.symbol})` : '';
  const headerLabel = `${descriptor.displayName}${symbolPart}${unitSuffix}`;

  const rangeText = `Range: ${descriptor.minValue} – ${effectiveMax}${descriptor.unit ? ' ' + descriptor.unit : ''} (default ${descriptor.defaultValue})`;
  const fullHelp = descriptor.help ? `${descriptor.help}\n\n${rangeText}` : rangeText;

  const commitText = (raw: string) => {
    setDraft(raw);
    const parsed = Number(raw.replace(',', '.'));
    if (raw.trim() !== '' && Number.isFinite(parsed)) {
      onChange(descriptor.key, parsed);
    }
  };

  return (
    <div className="my-0.5 px-1.5 py-1.5 bg-[#141724] rounded border border-[#1F2436]">
      <div className="flex items-center gap-1.5">
        <span className="flex-1 text-[11px] font-semibold text-[#F1F5F9] leading-tight">
          {headerLabel}
        </span>
        <HelpBadge text={fullHelp} />
        <input
          type="text"
          disabled={disabled}
          value={draft}
          onChange={(e) => commitText(e.target.value)}
          onBlur={() => setDraft(Number.isFinite(value) ? Number(value.toFixed(6)).toString() : '0')}
          className="w-[78px] h-[22px] px-1.5 py-0.5 text-right text-xs font-mono bg-[#202438] text-[#F1F5F9] border border-[#2A2F45] rounded focus:outline-none focus:border-[#00D2FF] disabled:opacity-50"
        />
      </div>
      <input
        type="range"
        disabled={disabled}
        min={descriptor.minValue}
        max={effectiveMax}
        step={descriptor.step}
        value={Math.min(effectiveMax, Math.max(descriptor.minValue, Number.isFinite(value) ? value : descriptor.defaultValue))}
        onChange={(e) => onChange(descriptor.key, Number(e.target.value))}
        className="lab-slider mt-1.5"
      />
    </div>
  );
}
