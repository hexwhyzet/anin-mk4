import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

const backend = 'http://127.0.0.1:8770'

export default defineConfig({
  plugins: [react()],
  server: {
    fs: { allow: ['..'] }, // ../design-system lives next to frontend/
    proxy: {
      '/ws': { target: backend, ws: true },
      '/cam': backend,
    },
  },
})
