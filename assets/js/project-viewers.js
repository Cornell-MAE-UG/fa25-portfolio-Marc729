(() => {
  'use strict';

  const content = document.querySelector('.project-content');
  if (!content) return;

  content.querySelectorAll('pre').forEach((pre, index) => {
    const code = pre.querySelector('code');
    if (!code || pre.closest('.code-viewer')) return;

    const block = pre.closest('.highlighter-rouge') || pre.closest('.highlight') || pre;
    const languageClass = `${block.className} ${code.className}`.match(/language-([\w+-]+)/);
    const language = languageClass ? languageClass[1].toUpperCase() : 'Code';
    const viewer = document.createElement('div');
    viewer.className = 'code-viewer';
    const toolbar = document.createElement('div');
    toolbar.className = 'viewer-toolbar';
    const title = document.createElement('span');
    title.className = 'viewer-title';
    title.textContent = language;
    const actions = document.createElement('div');
    actions.className = 'viewer-actions';
    const copy = document.createElement('button');
    copy.type = 'button';
    copy.textContent = 'Copy';
    copy.setAttribute('aria-label', `Copy ${language} code`);
    const expand = document.createElement('button');
    expand.type = 'button';
    expand.textContent = 'Expand';
    expand.setAttribute('aria-expanded', 'false');
    pre.id = pre.id || `project-code-${index + 1}`;
    pre.tabIndex = 0;
    pre.setAttribute('role', 'region');
    pre.setAttribute('aria-label', `${language} source code`);
    expand.setAttribute('aria-controls', pre.id);
    const status = document.createElement('span');
    status.className = 'visually-hidden';
    status.setAttribute('role', 'status');

    copy.addEventListener('click', async () => {
      try {
        await navigator.clipboard.writeText(code.textContent);
        copy.textContent = 'Copied';
        status.textContent = 'Code copied to clipboard.';
      } catch {
        const selection = window.getSelection();
        const range = document.createRange();
        range.selectNodeContents(code);
        selection.removeAllRanges();
        selection.addRange(range);
        copy.textContent = 'Code selected';
        status.textContent = 'Copy is unavailable. Code selected for manual copying.';
      }
      window.setTimeout(() => { copy.textContent = 'Copy'; }, 2000);
    });

    expand.addEventListener('click', () => {
      const expanded = viewer.classList.toggle('is-expanded');
      expand.textContent = expanded ? 'Collapse' : 'Expand';
      expand.setAttribute('aria-expanded', String(expanded));
    });

    actions.append(copy, expand);
    toolbar.append(title, actions);
    block.before(viewer);
    viewer.append(toolbar, block, status);
  });

  content.querySelectorAll('table').forEach((table, index) => {
    if (table.closest('.table-scroll')) return;
    const wrapper = document.createElement('div');
    wrapper.className = 'table-scroll';
    wrapper.tabIndex = 0;
    wrapper.setAttribute('role', 'region');
    wrapper.setAttribute('aria-label', `Project table ${index + 1}, scroll horizontally if needed`);
    table.before(wrapper);
    wrapper.append(table);
  });

  content.querySelectorAll('.pdf-viewer').forEach((viewer, index) => {
    const button = viewer.querySelector('[data-pdf-expand]');
    const frame = viewer.querySelector('iframe');
    if (!button || !frame) return;
    button.hidden = false;
    frame.id = frame.id || `project-pdf-${index + 1}`;
    button.setAttribute('aria-controls', frame.id);

    button.addEventListener('click', () => {
      const expanded = viewer.classList.toggle('is-expanded');
      button.textContent = expanded ? 'Collapse' : 'Expand';
      button.setAttribute('aria-expanded', String(expanded));
    });
  });
})();
