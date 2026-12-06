import { useRef, useState } from 'react';

interface HelpBadgeProps {
  text: string | null | undefined;
}

export function HelpBadge({ text }: HelpBadgeProps) {
  const [pos, setPos] = useState<{ left: number; top: number } | null>(null);
  const badgeRef = useRef<HTMLSpanElement | null>(null);

  if (!text) return null;

  const show = () => {
    const el = badgeRef.current;
    if (!el) return;
    const rect = el.getBoundingClientRect();
    const maxW = 400;
    const left = Math.min(Math.max(8, rect.left), Math.max(8, window.innerWidth - maxW - 16));
    const top = rect.bottom + 6 + 180 > window.innerHeight ? Math.max(8, rect.top - 10) : rect.bottom + 6;
    setPos({ left, top });
  };

  return (
    <span
      ref={badgeRef}
      onMouseEnter={show}
      onMouseLeave={() => setPos(null)}
      className="inline-flex items-center justify-center w-4 h-4 ml-1.5 rounded-full border border-[#3E4668] bg-[#1C2032] text-[#00D2FF] text-[10px] font-bold cursor-help shrink-0 hover:bg-[#22385A] hover:border-[#00D2FF] pointer-events-auto"
    >
      ?
      {pos && (
        <div
          style={{ left: `${pos.left}px`, top: `${pos.top}px` }}
          className="fixed z-50 max-w-[400px] px-2.5 py-2 rounded border border-[#3E4668] bg-[#1C2032] text-[#F1F5F9] text-xs font-normal leading-relaxed whitespace-pre-line shadow-xl pointer-events-none"
        >
          {text}
        </div>
      )}
    </span>
  );
}
