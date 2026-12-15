/* Builds the sidebar from the h1/h2/h3 headings inside <main>.
   h1 = top level, h2 = nested once, h3 = nested twice.
   Edit or add headings and the sidebar updates by itself. */
(function () {
  var main = document.getElementById('content');
  var tocBox = document.getElementById('toc');
  var details = document.querySelector('.toc-details');
  if (!main || !tocBox) return;

  var headings = Array.prototype.slice.call(main.querySelectorAll('h1, h2, h3'));

  // Make sure every heading has a unique id to link to
  headings.forEach(function (h) {
    if (h.id) return;
    var base = h.textContent.trim().toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '') || 'section';
    var id = base, n = 2;
    while (document.getElementById(id)) { id = base + '-' + n++; }
    h.id = id;
  });

  // Build nested <ul> lists that mirror the heading levels
  var root = document.createElement('ul');
  var stack = [{ level: 1, ul: root }];
  var lastLi = null;
  var linkFor = {};

  headings.forEach(function (h) {
    var level = parseInt(h.tagName.charAt(1), 10);
    while (stack.length > 1 && stack[stack.length - 1].level > level) stack.pop();
    if (stack[stack.length - 1].level < level) {
      var sub = document.createElement('ul');
      (lastLi || root).appendChild(sub);
      stack.push({ level: level, ul: sub });
    }
    var li = document.createElement('li');
    li.className = 'toc-l' + level;
    var a = document.createElement('a');
    a.href = '#' + h.id;
    a.textContent = h.textContent.trim();
    li.appendChild(a);
    stack[stack.length - 1].ul.appendChild(li);
    linkFor[h.id] = a;
    lastLi = li;
  });
  tocBox.appendChild(root);

  // On narrow screens the contents start collapsed and close after a tap
  var narrow = window.matchMedia('(max-width: 992px)');
  if (details && narrow.matches) details.open = false;
  tocBox.addEventListener('click', function (e) {
    if (details && narrow.matches && e.target.closest && e.target.closest('a')) details.open = false;
  });

  // Highlight the section currently being read
  var current = null;
  function update() {
    var active = headings[0];
    for (var i = 0; i < headings.length; i++) {
      if (headings[i].getBoundingClientRect().top <= 120) active = headings[i]; else break;
    }
    if (window.innerHeight + window.scrollY >= document.documentElement.scrollHeight - 2) {
      active = headings[headings.length - 1];
    }
    if (active === current) return;
    current = active;

    Array.prototype.forEach.call(tocBox.querySelectorAll('a.active, a.in-section'), function (el) {
      el.classList.remove('active', 'in-section');
      el.removeAttribute('aria-current');
    });
    var a = linkFor[active.id];
    if (!a) return;
    a.classList.add('active');
    a.setAttribute('aria-current', 'location');
    for (var li = a.parentElement.parentElement.closest('li'); li; li = li.parentElement.closest('li')) {
      li.firstChild.classList.add('in-section');
    }

    // Keep the active link visible inside the sidebar's own scroll area
    var r = a.getBoundingClientRect(), b = tocBox.getBoundingClientRect();
    if (r.top < b.top + 40) tocBox.scrollTop -= (b.top + 40 - r.top);
    else if (r.bottom > b.bottom - 40) tocBox.scrollTop += (r.bottom - (b.bottom - 40));
  }

  var ticking = false;
  function onScroll() {
    if (ticking) return;
    ticking = true;
    window.requestAnimationFrame(function () { ticking = false; update(); });
  }
  window.addEventListener('scroll', onScroll, { passive: true });
  window.addEventListener('resize', onScroll);
  update();
})();