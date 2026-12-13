import { useEffect, useState } from 'react';

interface DecimalInputProps {
  value: number;
  onChange: (next: number) => void;
  /** Turns a typed number into the one actually used (e.g. a clamp); the field then shows it. */
  normalize?: (typed: number) => number;
  disabled?: boolean;
  className?: string;
}

const show = (v: number) => (Number.isFinite(v) ? Number(v.toFixed(6)).toString() : '0');

/**
 * A number field that always shows a decimal point, whatever the language of the browser
 * (DLS.I.8). A type="number" input is drawn by the browser in its own locale, so a Turkish
 * browser shows "0,1". A comma typed by the user is read as a decimal point.
 */
export function DecimalInput({ value, onChange, normalize, disabled, className }: DecimalInputProps) {
  const [draft, setDraft] = useState<string>(() => show(value));

  // Follow outside changes, but keep a half-typed draft such as "0." that already means this value.
  useEffect(() => {
    setDraft((d) => (Number(d.replace(',', '.')) === value ? d : show(value)));
  }, [value]);

  return (
    <input
      type="text"
      inputMode="decimal"
      disabled={disabled}
      value={draft}
      onChange={(e) => {
        const raw = e.target.value;
        setDraft(raw);
        const parsed = Number(raw.replace(',', '.'));
        if (raw.trim() === '' || !Number.isFinite(parsed)) return;
        const used = normalize ? normalize(parsed) : parsed;
        if (used !== parsed) setDraft(show(used));
        onChange(used);
      }}
      onBlur={() => setDraft(show(value))}
      className={className}
    />
  );
}
