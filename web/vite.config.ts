import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

export default defineConfig({
  plugins: [react()],
  base: './',
  // The Java robot library lives next to this folder and is bundled in as text.
  server: { port: 5180, strictPort: true, fs: { allow: ['..'] } },
})
