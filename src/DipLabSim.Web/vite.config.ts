import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  plugins: [react(), tailwindcss()],
  resolve: {
    alias: {
      'plotly.js': 'plotly.js-dist-min',
    },
  },
  server: {
    port: 5173,
    // Lets the page also reach the API through its own address: /api and /hubs are passed on.
    proxy: {
      '/api': 'http://localhost:5063',
      '/hubs': { target: 'http://localhost:5063', ws: true },
    },
  },
});
