import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

// Relative paths, so the site works at https://<user>.github.io/<any-repo-name>/
// and at a custom domain without changing this file.
export default defineConfig({
  base: './',
  plugins: [react()],
})
