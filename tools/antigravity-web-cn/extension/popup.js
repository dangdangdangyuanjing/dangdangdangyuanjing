'use strict';
const buttons = Array.from(document.querySelectorAll('button[data-locale]'));
const keepBrandInput = document.getElementById('keepBrand');
const statusEl = document.getElementById('status');

function renderState(locale, brandTitle) {
  for (const btn of buttons) {
    btn.classList.toggle('active', btn.dataset.locale === locale);
  }
  keepBrandInput.checked = brandTitle !== 'translated';
}

function broadcastPrefs(prefs) {
  chrome.storage.local.set(prefs);
  chrome.tabs.query({ active: true, currentWindow: true }, (tabs) => {
    const tab = tabs && tabs[0];
    if (!tab || !tab.id) return;
    chrome.tabs.sendMessage(tab.id, { type: 'ag-web-cn:set-prefs', prefs }, () => {
      if (chrome.runtime.lastError) {
        statusEl.textContent = '设置已保存，打开或刷新 Antigravity 网页后立即生效。';
      } else {
        statusEl.textContent = '已实时切换界面语言！';
      }
    });
  });
}

chrome.storage.local.get(['locale', 'brandTitle'], (res) => {
  const locale = ['zh-CN', 'zh-TW', 'en'].includes(res.locale) ? res.locale : 'zh-CN';
  const brandTitle = res.brandTitle === 'translated' ? 'translated' : 'english';
  renderState(locale, brandTitle);
});

for (const btn of buttons) {
  btn.addEventListener('click', () => {
    const locale = btn.dataset.locale;
    renderState(locale, keepBrandInput.checked ? 'english' : 'translated');
    broadcastPrefs({ locale });
  });
}

keepBrandInput.addEventListener('change', () => {
  const brandTitle = keepBrandInput.checked ? 'english' : 'translated';
  broadcastPrefs({ brandTitle });
});
