<!-- App.vue - 应用根组件（全屏沉浸式地图容器） -->
<template>
  <div id="app">
    <main class="main-content">
      <OsmMap />
    </main>
  </div>
</template>

<script>
import OsmMap from './components/mapView.vue';

export default {
  name: 'App',
  components: {
    OsmMap
  }
};
</script>

<style>
*,
*::before,
*::after {
  margin: 0;
  padding: 0;
  box-sizing: border-box;
}

html,
body {
  height: 100%;
  width: 100%;
  overflow: hidden;
  background-color: #eef2f6;
  color: #0f172a;
  font-family: 'PingFang SC', 'Hiragino Sans GB', 'Microsoft YaHei', -apple-system,
    BlinkMacSystemFont, 'SF Pro Text', 'Segoe UI', Roboto, sans-serif;
  -webkit-font-smoothing: antialiased;
  -moz-osx-font-smoothing: grayscale;
}

#app {
  height: 100vh;
  height: 100dvh;
  width: 100%;
  position: relative;
}

.main-content {
  position: absolute;
  inset: 0;
  overflow: hidden;
}
</style>
