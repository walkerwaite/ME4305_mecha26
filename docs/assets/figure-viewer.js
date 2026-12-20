const viewer = document.querySelector(".figure-viewer");
if (viewer && typeof viewer.showModal === "function") {
  const image = viewer.querySelector("img");
  document.querySelectorAll("a[data-figure]").forEach(link => {
    link.addEventListener("click", event => {
      if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      image.src = link.href;
      image.alt = link.querySelector("img").alt;
      viewer.showModal();
    });
  });
  viewer.querySelector("button").addEventListener("click", () => viewer.close());
}
