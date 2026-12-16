import React, { useRef, useState } from 'react';

interface SplitPaneProps {
  direction?: 'horizontal' | 'vertical';
  initialRatio?: number;
  minRatio?: number;
  maxRatio?: number;
  first: React.ReactNode;
  second: React.ReactNode;
}

export const SplitPane: React.FC<SplitPaneProps> = ({
  direction = 'horizontal',
  initialRatio = 0.65,
  minRatio = 0.2,
  maxRatio = 0.85,
  first,
  second,
}) => {
  const [ratio, setRatio] = useState(initialRatio);
  const containerRef = useRef<HTMLDivElement>(null);

  const onMouseDown = (e: React.MouseEvent) => {
    e.preventDefault();
    const container = containerRef.current;
    if (!container) return;

    const rect = container.getBoundingClientRect();
    const onMove = (ev: MouseEvent) => {
      const next =
        direction === 'horizontal'
          ? (ev.clientX - rect.left) / rect.width
          : (ev.clientY - rect.top) / rect.height;
      setRatio(Math.max(minRatio, Math.min(maxRatio, next)));
    };
    const onUp = () => {
      window.removeEventListener('mousemove', onMove);
      window.removeEventListener('mouseup', onUp);
    };
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
  };

  return (
    <div ref={containerRef} className={`split-pane ${direction}`}>
      <div style={{ flex: `0 0 ${(ratio * 100).toFixed(2)}%`, minWidth: 0, minHeight: 0, display: 'flex' }}>
        {first}
      </div>
      <div className={`split-divider ${direction}`} onMouseDown={onMouseDown} />
      <div style={{ flex: '1 1 0%', minWidth: 0, minHeight: 0, display: 'flex' }}>{second}</div>
    </div>
  );
};
