(function () {
  var box = document.getElementById('lightbox');
  var big = document.getElementById('lightbox-img');
  if (!box || !big) return;
  document.querySelectorAll('.photo img').forEach(function (img) {
    img.addEventListener('click', function () {
      big.src = img.src;
      big.alt = img.alt;
      box.classList.add('open');
    });
  });
  box.addEventListener('click', function () {
    box.classList.remove('open');
  });
  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape') box.classList.remove('open');
  });
})();
