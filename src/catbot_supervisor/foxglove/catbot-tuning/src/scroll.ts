export function makeScrollRegion(root: HTMLElement, padding: string): HTMLDivElement {
  // Absolute children do not give their parent a height. Foxglove supplies
  // the panel slot; fill it explicitly so the scroll viewport cannot collapse.
  root.style.width = "100%";
  root.style.height = "100%";
  root.style.minHeight = "0";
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
