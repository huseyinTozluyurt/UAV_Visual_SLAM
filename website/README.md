# From Sparse Visual SLAM to Dense Indoor Maps

The paper website of the Indoor Visual SLAM and Navigation project, built with React and Vite and published with GitHub Pages.

## Run it on your computer

Needs Node.js 22.12 or newer.

```bash
npm install
npm run dev        # opens a local address that updates while you edit
npm run build      # writes the finished site to dist/
```

## Publish it

The site is at https://huseyintozluyurt.github.io/UAV_Visual_SLAM/. Every push to `main` that changes this folder rebuilds and publishes it, through `.github/workflows/deploy.yml` in the root of the repository. In **Settings > Pages**, **Source** must be **GitHub Actions**. If a run failed because of that setting, change it and run the workflow again from the **Actions** tab.

## Edit it

| File | Content |
|---|---|
| `src/Paper.jsx` | The text of the paper, with its tables and equations |
| `src/meta.js` | Title, author, date, code link, sections and references. The order here sets the numbering |
| `src/Architecture.jsx` | The data flow diagram |
| `src/parts.jsx` | Building blocks: figures, tables, equations and cross-references |
| `src/paper.css` | The design, including the print layout |
| `public/figures/` | The images |

To add a figure, put the image in `public/figures/`, add an id to `figures` in `src/meta.js`, and use `<Fig id="...">` in `src/Paper.jsx`. `<Ref fig="..." />` refers to it by number.

Fill in `codeUrl` in `src/meta.js` once the project's code is public. For a PDF, print the page from the browser.
