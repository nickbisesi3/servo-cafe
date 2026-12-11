import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// https://vite.dev/config/
export default defineConfig({
  // Relative asset paths: Viam serves the app under /machine/<id>/ and injects a <base href>,
  // so paths that start with / would miss the app's files.
  base: './',
  plugins: [react()],
})
