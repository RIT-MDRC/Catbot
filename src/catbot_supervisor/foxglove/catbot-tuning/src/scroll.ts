// Foxglove does not scroll extension panels natively: wheel events over a
// panel are swallowed by the app before a plain `overflow: auto` element can
// use them, so a panel taller than its layout slot is simply cut off. Give
// the panel an explicit scroll region instead: an absolutely positioned
// inner element that owns the panel's full area, scrolls itself, and
// handles wheel events directly (preventing default so the app never sees
// them). Touch scrolling is left to the browser via `touch-action: pan-y`
// plus the region's own overflow.
export function makeScrollRegion(root: HTMLElement, padding: string): HTMLDivElement {
  root.style.position = "relative";
  root.style.overflow = "hidden";
  const scroller = document.createElement("div");
  scroller.setAttribute("data-scroll-region", "");
  scroller.style.cssText =
    `position:absolute;inset:0;overflow-y:auto;overflow-x:hidden;padding:${padding};` +
    "box-sizing:border-box;overscroll-behavior:contain;scrollbar-width:thin;touch-action:pan-y";
  scroller.addEventListener(
    "wheel",
    (event) => {
      const unit =
        event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? scroller.clientHeight : 1;
      if (event.deltaY === 0) {
        return;
      }
      scroller.scrollTop += event.deltaY * unit;
      event.preventDefault();
      event.stopPropagation();
    },
    { passive: false },
  );
  root.append(scroller);
  return scroller;
}
