<template>
  <div class="map-shell" @click="closeSuggestions">
    <!-- 全屏地图画布 -->
    <div
        class="map-canvas"
        :class="{ 'osm-refined': mapStyle === 'osm' }"
        ref="map"
    ></div>

    <!-- 顶部浮动提示 Toast（替代原生 alert） -->
    <transition name="toast-fade">
      <div v-if="toast.visible" :class="['toast-banner', `toast-${toast.type}`]" role="status">
        <span class="toast-dot"></span>
        <span class="toast-text">{{ toast.message }}</span>
        <button type="button" class="toast-close" @click="hideToast" aria-label="关闭提示">×</button>
      </div>
    </transition>

    <!-- 左侧主导航控制卡片 -->
    <aside class="nav-card" @click.stop>
      <!-- 品牌头与路网状态 -->
      <header class="card-header">
        <div class="brand-group">
          <div class="brand-icon" aria-hidden="true">
            <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1" stroke-linecap="round" stroke-linejoin="round">
              <polygon points="3 11 22 2 13 21 11 13 3 11" />
            </svg>
          </div>
          <div>
            <h1 class="brand-title">贵溪 · 鹰潭导航</h1>
            <p class="brand-subtitle">OSM 开源路网 · A* 智能路径规划</p>
          </div>
        </div>

        <span :class="['status-pill', `status-${networkStatus}`]" :title="networkStatusTitle">
          <span class="status-dot"></span>
          <span>{{ networkStatusLabel }}</span>
        </span>
      </header>

      <!-- 起终点输入组（带连接轨道 + 一键互换） -->
      <div class="points-composer">
        <div class="points-track" aria-hidden="true">
          <span class="track-dot track-start"></span>
          <span class="track-line"></span>
          <span class="track-dot track-end"></span>
        </div>

        <div class="points-inputs">
          <!-- 起点输入 -->
          <div class="input-row">
            <input
                v-model="startSearch"
                @input="handleStartSearchInput"
                placeholder="输入起点，或在地图点击"
                class="point-input"
                autocomplete="off"
            />
            <button
                v-if="startSearch || startPoint"
                type="button"
                class="clear-btn"
                @click="clearStartPoint"
                title="清除起点"
                aria-label="清除起点"
            >
              ×
            </button>

            <div v-if="startSuggestions.length" class="suggestions-menu">
              <button
                  v-for="suggestion in startSuggestions"
                  :key="suggestion.id"
                  type="button"
                  @click="selectStartLocation(suggestion)"
                  class="suggestion-item"
              >
                <svg class="pin-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
                  <path d="M21 10c0 7-9 13-9 13S3 17 3 10a9 9 0 1 1 18 0z" />
                  <circle cx="12" cy="10" r="3" />
                </svg>
                <span class="suggestion-name">{{ suggestion.name }}</span>
              </button>
            </div>
          </div>

          <div class="input-divider"></div>

          <!-- 终点输入 -->
          <div class="input-row">
            <input
                v-model="endSearch"
                @input="handleEndSearchInput"
                placeholder="输入终点，或在地图点击"
                class="point-input"
                autocomplete="off"
            />
            <button
                v-if="endSearch || endPoint"
                type="button"
                class="clear-btn"
                @click="clearEndPoint"
                title="清除终点"
                aria-label="清除终点"
            >
              ×
            </button>

            <div v-if="endSuggestions.length" class="suggestions-menu">
              <button
                  v-for="suggestion in endSuggestions"
                  :key="suggestion.id"
                  type="button"
                  @click="selectEndLocation(suggestion)"
                  class="suggestion-item"
              >
                <svg class="pin-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
                  <path d="M21 10c0 7-9 13-9 13S3 17 3 10a9 9 0 1 1 18 0z" />
                  <circle cx="12" cy="10" r="3" />
                </svg>
                <span class="suggestion-name">{{ suggestion.name }}</span>
              </button>
            </div>
          </div>
        </div>

        <!-- 交换起终点按钮 -->
        <button
            type="button"
            class="swap-btn"
            :disabled="loading || (!startPoint && !endPoint && !startSearch && !endSearch)"
            @click="swapPoints"
            title="互换起点与终点"
            aria-label="互换起点与终点"
        >
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <path d="M7 16V4m0 0L3 8m4-4l4 4" />
            <path d="M17 8v12m0 0l4-4m-4 4l-4-4" />
          </svg>
        </button>
      </div>

      <!-- 路径策略分段切换 -->
      <div class="mode-segmented" role="tablist" aria-label="路径规划策略">
        <button
            type="button"
            role="tab"
            :aria-selected="routeMode === 'fastest'"
            :class="['segment-btn', { active: routeMode === 'fastest' }]"
            :disabled="loading"
            @click="setRouteMode('fastest')"
        >
          <svg class="segment-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <polygon points="13 2 3 14 12 14 11 22 21 10 12 10 13 2" />
          </svg>
          <span>最快路线</span>
        </button>
        <button
            type="button"
            role="tab"
            :aria-selected="routeMode === 'shortest'"
            :class="['segment-btn', { active: routeMode === 'shortest' }]"
            :disabled="loading"
            @click="setRouteMode('shortest')"
        >
          <svg class="segment-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <circle cx="6" cy="19" r="3" />
            <path d="M9 19h8.5a3.5 3.5 0 0 0 0-7h-11a3.5 3.5 0 0 1 0-7H15" />
            <circle cx="18" cy="5" r="3" />
          </svg>
          <span>最短距离</span>
        </button>
      </div>

      <!-- 选点坐标胶囊或引导提示 -->
      <div v-if="startPoint || endPoint" class="coords-summary">
        <div v-if="startPoint" class="coord-chip">
          <span class="chip-dot chip-start"></span>
          <span class="chip-label">起点</span>
          <span class="chip-value">{{ formatCoordinate(startPoint) }}</span>
        </div>
        <div v-if="endPoint" class="coord-chip">
          <span class="chip-dot chip-end"></span>
          <span class="chip-label">终点</span>
          <span class="chip-value">{{ formatCoordinate(endPoint) }}</span>
        </div>
      </div>

      <div v-if="!startPoint || !endPoint" class="guide-banner">
        <span class="guide-pulse"></span>
        <span>{{ !startPoint ? '点击地图任意位置选择起点，或在上方搜索' : '继续点击地图选择终点' }}</span>
      </div>

      <!-- 操作按钮组 -->
      <div class="card-actions">
        <button
            type="button"
            class="btn-primary"
            :disabled="!startPoint || !endPoint || loading"
            @click="findShortestPath"
        >
          <span v-if="loading" class="spinner" aria-hidden="true"></span>
          <svg v-else class="btn-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
            <path d="M5 12h14" />
            <path d="m12 5 7 7-7 7" />
          </svg>
          <span>{{ loading ? '正在规划路线...' : '规划路线' }}</span>
        </button>

        <button
            type="button"
            class="btn-ghost"
            :disabled="loading || (!startPoint && !endPoint && !routeInfo && !startSearch && !endSearch)"
            @click="resetPoints"
        >
          重置
        </button>
      </div>
    </aside>

    <!-- 右侧路线详情与分步导航抽屉 -->
    <transition name="drawer-slide">
      <aside
          v-if="routeInfo"
          :class="['route-drawer', { collapsed: routeDrawerCollapsed }]"
          @click.stop
      >
        <div class="drawer-header">
          <div class="drawer-title-row">
            <h2>路线详情</h2>
            <span class="mode-badge">
              {{ routeInfo.mode === 'shortest' ? '最短距离' : '最快路线' }}
            </span>
          </div>
          <button
              type="button"
              class="icon-circle-btn"
              @click="routeDrawerCollapsed = !routeDrawerCollapsed"
              :title="routeDrawerCollapsed ? '展开导航步骤' : '收起导航步骤'"
              :aria-label="routeDrawerCollapsed ? '展开导航步骤' : '收起导航步骤'"
          >
            <svg
                :class="['chevron-icon', { rotated: routeDrawerCollapsed }]"
                viewBox="0 0 24 24"
                fill="none"
                stroke="currentColor"
                stroke-width="2.2"
                stroke-linecap="round"
                stroke-linejoin="round"
            >
              <path d="m18 15-6-6-6 6" />
            </svg>
          </button>
        </div>

        <!-- 核心指标卡 -->
        <div class="kpi-grid">
          <div class="kpi-card kpi-primary">
            <span class="kpi-label">预计用时</span>
            <strong class="kpi-value">{{ formatDuration(routeInfo.totalDuration) }}</strong>
          </div>
          <div class="kpi-card">
            <span class="kpi-label">总里程</span>
            <strong class="kpi-value">{{ formatDistance(routeInfo.totalDistance) }}</strong>
          </div>
        </div>

        <!-- 可折叠的分步导航时间线 -->
        <div v-show="!routeDrawerCollapsed" class="steps-section">
          <div class="steps-header">
            <span>分步引导</span>
            <span class="steps-count">共 {{ routeInfo.steps.length }} 步 · 点击定位</span>
          </div>
          <ol class="steps-list">
            <li
                v-for="(step, index) in routeInfo.steps"
                :key="index"
                :class="['step-item', { active: activeStepIndex === index }]"
                @click="focusStep(index)"
            >
              <div class="step-icon-badge" :class="getStepBadgeClass(step.instruction, index)">
                <svg v-if="getStepIconType(step.instruction) === 'left'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
                  <path d="M9 14 4 9l5-5" />
                  <path d="M20 20v-7a4 4 0 0 0-4-4H4" />
                </svg>
                <svg v-else-if="getStepIconType(step.instruction) === 'right'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
                  <path d="m15 14 5-5-5-5" />
                  <path d="M4 20v-7a4 4 0 0 1 4-4h12" />
                </svg>
                <svg v-else-if="getStepIconType(step.instruction) === 'uturn'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
                  <path d="M9 14 4 9l5-5" />
                  <path d="M4 9h10.5a5.5 5.5 0 0 1 0 11H11" />
                </svg>
                <svg v-else-if="getStepIconType(step.instruction) === 'arrive'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
                  <path d="M21 10c0 7-9 13-9 13S3 17 3 10a9 9 0 1 1 18 0z" />
                  <circle cx="12" cy="10" r="3" />
                </svg>
                <svg v-else viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
                  <path d="M12 19V5" />
                  <path d="m5 12 7-7 7 7" />
                </svg>
              </div>

              <div class="step-body">
                <div class="step-instruction">{{ step.instruction }}</div>
                <div class="step-meta">
                  <span>{{ formatDistance(step.distance) }}</span>
                  <span class="meta-sep">·</span>
                  <span>{{ formatStepDuration(step.duration) }}</span>
                  <span v-if="step.roadName" class="road-tag">{{ step.roadName }}</span>
                </div>
              </div>

              <span class="step-index">{{ index + 1 }}</span>
            </li>
          </ol>
        </div>
      </aside>
    </transition>

    <!-- 右下角地图工具栏（底图切换 + 路网开关 + 定位 + 缩放） -->
    <div class="map-toolbar" @click.stop>
      <div class="toolbar-group style-switcher" role="group" aria-label="底图风格">
        <button
            v-for="styleOption in mapStyleOptions"
            :key="styleOption.id"
            type="button"
            :class="['tool-pill', { active: mapStyle === styleOption.id }]"
            @click="switchMapStyle(styleOption.id)"
        >
          {{ styleOption.label }}
        </button>
      </div>

      <div class="toolbar-group">
        <button
            type="button"
            :class="['tool-btn', { active: showRoads }]"
            @click="toggleRoadsOverlay"
            :title="showRoads ? '隐藏路网线' : '显示路网线'"
        >
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <path d="M4 19 8 5" />
            <path d="m16 5 4 14" />
            <path d="M12 6v2" />
            <path d="M12 11v2" />
            <path d="M12 16v2" />
          </svg>
          <span>路网</span>
        </button>

        <button
            type="button"
            class="tool-btn"
            @click="recenterMap"
            :title="routeInfo ? '适配当前路线' : '回到默认视角'"
        >
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <circle cx="12" cy="12" r="3" />
            <path d="M12 2v3" />
            <path d="M12 19v3" />
            <path d="M2 12h3" />
            <path d="M19 12h3" />
          </svg>
        </button>
      </div>

      <div class="toolbar-group zoom-group">
        <button type="button" class="zoom-btn" @click="zoomIn" title="放大" aria-label="放大">+</button>
        <div class="zoom-divider"></div>
        <button type="button" class="zoom-btn" @click="zoomOut" title="缩小" aria-label="缩小">−</button>
      </div>
    </div>

    <!-- 左下角轻量化版权微标 -->
    <div class="brand-watermark">
      <span>贵溪 · 鹰潭导航系统</span>
      <span class="watermark-sep">·</span>
      <span>© OpenStreetMap</span>
    </div>
  </div>
</template>

<script>
import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import api from '../services/api';
import {searchAmapSuggestions} from '../services/amap';

const SEARCH_DEBOUNCE_MS = 300;
const DEFAULT_CENTER = [28.2825, 117.1286];
const DEFAULT_ZOOM = 13;

const TILE_LAYERS = {
  osm: {
    url: 'https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
    options: {
      attribution: '© OpenStreetMap contributors',
      maxZoom: 19
    }
  },
  voyager: {
    url: 'https://{s}.basemaps.cartocdn.com/rastertiles/voyager/{z}/{x}/{y}{r}.png',
    options: {
      attribution: '© OpenStreetMap · © CARTO',
      subdomains: 'abcd',
      maxZoom: 20
    }
  },
  positron: {
    url: 'https://{s}.basemaps.cartocdn.com/light_all/{z}/{x}/{y}{r}.png',
    options: {
      attribution: '© OpenStreetMap · © CARTO',
      subdomains: 'abcd',
      maxZoom: 20
    }
  }
};

export default {
  name: 'MapNavigation',

  data() {
    return {
      map: null,
      tileLayer: null,
      roadRenderer: null,
      roadsLayer: null,
      pathOutlineLayer: null,
      pathLayer: null,
      startPoint: null,
      endPoint: null,
      startMarker: null,
      endMarker: null,
      routeInfo: null,
      routeMode: 'fastest',
      mapStyle: 'osm',
      mapStyleOptions: [
        {id: 'osm', label: '中文标准'},
        {id: 'voyager', label: '现代质感'},
        {id: 'positron', label: '极简浅色'}
      ],
      showRoads: true,
      roadCount: 0,
      networkStatus: 'loading', // loading | ready | error
      routeDrawerCollapsed: false,
      activeStepIndex: null,
      navigationMarkers: [],
      loading: false,
      startSearch: '',
      endSearch: '',
      startSuggestions: [],
      endSuggestions: [],
      startSearchTimer: null,
      endSearchTimer: null,
      startSearchSeq: 0,
      endSearchSeq: 0,
      toast: {
        visible: false,
        message: '',
        type: 'info'
      },
      toastTimer: null
    };
  },

  computed: {
    networkStatusLabel() {
      if (this.networkStatus === 'ready') {
        return `${this.roadCount.toLocaleString()} 路段`;
      }
      if (this.networkStatus === 'error') {
        return '服务离线';
      }
      return '加载路网';
    },

    networkStatusTitle() {
      if (this.networkStatus === 'ready') {
        return `已加载 ${this.roadCount} 条本地路网数据`;
      }
      if (this.networkStatus === 'error') {
        return '无法连接后端服务 (http://localhost:8081)';
      }
      return '正在加载本地 OSM 路网';
    }
  },

  mounted() {
    this.initMap();
    this.resizeMap();
    window.addEventListener('resize', this.resizeMap);
  },

  beforeUnmount() {
    window.removeEventListener('resize', this.resizeMap);
    this.clearSearchTimers();
    if (this.toastTimer) {
      clearTimeout(this.toastTimer);
      this.toastTimer = null;
    }
    if (this.map) {
      this.map.remove();
      this.map = null;
    }
  },

  methods: {
    showToast(message, type = 'info') {
      if (this.toastTimer) {
        clearTimeout(this.toastTimer);
      }
      this.toast = {visible: true, message, type};
      this.toastTimer = setTimeout(() => {
        this.toast.visible = false;
        this.toastTimer = null;
      }, 3800);
    },

    hideToast() {
      if (this.toastTimer) {
        clearTimeout(this.toastTimer);
        this.toastTimer = null;
      }
      this.toast.visible = false;
    },

    outOfChina(lat, lng) {
      if (lng < 72.004 || lng > 137.8347) {
        return true;
      }
      return lat < 0.8293 || lat > 55.8271;
    },

    transformLat(x, y) {
      const PI = Math.PI;
      let ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * Math.sqrt(Math.abs(x));
      ret += (20.0 * Math.sin(6.0 * x * PI) + 20.0 * Math.sin(2.0 * x * PI)) * 2.0 / 3.0;
      ret += (20.0 * Math.sin(y * PI) + 40.0 * Math.sin(y / 3.0 * PI)) * 2.0 / 3.0;
      ret += (160.0 * Math.sin(y / 12.0 * PI) + 320 * Math.sin(y * PI / 30.0)) * 2.0 / 3.0;
      return ret;
    },

    transformLng(x, y) {
      const PI = Math.PI;
      let ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * Math.sqrt(Math.abs(x));
      ret += (20.0 * Math.sin(6.0 * x * PI) + 20.0 * Math.sin(2.0 * x * PI)) * 2.0 / 3.0;
      ret += (20.0 * Math.sin(x * PI) + 40.0 * Math.sin(x / 3.0 * PI)) * 2.0 / 3.0;
      ret += (150.0 * Math.sin(x / 12.0 * PI) + 300.0 * Math.sin(x / 30.0 * PI)) * 2.0 / 3.0;
      return ret;
    },

    gcj02ToWGS84(lat, lng) {
      if (this.outOfChina(lat, lng)) {
        return {lat, lng};
      }

      const PI = Math.PI;
      const eccentricitySquared = 0.006693421622965943;
      let dLat = this.transformLat(lng - 105.0, lat - 35.0);
      let dLng = this.transformLng(lng - 105.0, lat - 35.0);
      let radLat = lat / 180.0 * PI;
      let magic = Math.sin(radLat);
      magic = 1 - eccentricitySquared * magic * magic;
      let sqrtMagic = Math.sqrt(magic);
      dLat = (dLat * 180.0) / ((6378245.0 * (1 - eccentricitySquared)) / (magic * sqrtMagic) * PI);
      dLng = (dLng * 180.0) / (6378245.0 / sqrtMagic * Math.cos(radLat) * PI);

      return {
        lat: lat - dLat,
        lng: lng - dLng
      };
    },

    initMap() {
      this.map = L.map(this.$refs.map, {
        preferCanvas: true,
        zoomControl: false,
        attributionControl: false
      }).setView(DEFAULT_CENTER, DEFAULT_ZOOM);

      this.applyTileLayer(this.mapStyle);

      this.roadRenderer = L.canvas({padding: 0.5});
      this.roadsLayer = L.layerGroup().addTo(this.map);

      this.loadRoadNetwork();
      this.map.on('click', this.handleMapClick);
    },

    applyTileLayer(styleId) {
      const config = TILE_LAYERS[styleId] || TILE_LAYERS.osm;
      if (this.tileLayer) {
        this.map.removeLayer(this.tileLayer);
      }
      this.tileLayer = L.tileLayer(config.url, config.options).addTo(this.map);
      this.tileLayer.bringToBack();
    },

    switchMapStyle(styleId) {
      if (this.mapStyle === styleId) {
        return;
      }
      this.mapStyle = styleId;
      this.applyTileLayer(styleId);
    },

    toggleRoadsOverlay() {
      this.showRoads = !this.showRoads;
      if (!this.map || !this.roadsLayer) {
        return;
      }
      if (this.showRoads) {
        this.roadsLayer.addTo(this.map);
      } else {
        this.map.removeLayer(this.roadsLayer);
      }
    },

    recenterMap() {
      if (!this.map) {
        return;
      }
      if (this.pathLayer) {
        this.fitRouteBounds();
      } else {
        this.map.flyTo(DEFAULT_CENTER, DEFAULT_ZOOM, {duration: 0.6});
      }
    },

    zoomIn() {
      this.map?.zoomIn();
    },

    zoomOut() {
      this.map?.zoomOut();
    },

    async loadRoadNetwork() {
      this.networkStatus = 'loading';
      try {
        const response = await api.get('/roads');
        if (!this.map) {
          return;
        }
        const roads = response.data.roads || [];
        this.roadCount = roads.length;
        this.drawRoads(roads);
        this.networkStatus = 'ready';
      } catch (error) {
        console.error('加载道路数据失败:', error);
        this.networkStatus = 'error';
        this.showToast('无法连接后端导航服务，请确认已启动端口 8081', 'error');
      }
    },

    drawRoads(roads) {
      if (!this.roadsLayer) {
        return;
      }
      this.roadsLayer.clearLayers();
      roads.forEach(road => {
        if (road.coordinates.length >= 2) {
          const coordinates = road.coordinates.map(coord => [coord.lat, coord.lng]);
          L.polyline(coordinates, {
            renderer: this.roadRenderer,
            interactive: false,
            color: '#64748b',
            weight: 1.6,
            opacity: 0.32
          }).addTo(this.roadsLayer);
        }
      });
    },

    clearSearchTimers() {
      if (this.startSearchTimer) {
        clearTimeout(this.startSearchTimer);
        this.startSearchTimer = null;
      }
      if (this.endSearchTimer) {
        clearTimeout(this.endSearchTimer);
        this.endSearchTimer = null;
      }
    },

    closeSuggestions() {
      this.startSuggestions = [];
      this.endSuggestions = [];
    },

    handleStartSearchInput() {
      if (this.startSearchTimer) {
        clearTimeout(this.startSearchTimer);
        this.startSearchTimer = null;
      }

      const keyword = this.startSearch.trim();
      const seq = ++this.startSearchSeq;
      if (keyword.length <= 1) {
        this.startSuggestions = [];
        return;
      }

      this.startSearchTimer = setTimeout(() => {
        this.startSearchTimer = null;
        this.fetchSuggestions(keyword, 'start', seq);
      }, SEARCH_DEBOUNCE_MS);
    },

    handleEndSearchInput() {
      if (this.endSearchTimer) {
        clearTimeout(this.endSearchTimer);
        this.endSearchTimer = null;
      }

      const keyword = this.endSearch.trim();
      const seq = ++this.endSearchSeq;
      if (keyword.length <= 1) {
        this.endSuggestions = [];
        return;
      }

      this.endSearchTimer = setTimeout(() => {
        this.endSearchTimer = null;
        this.fetchSuggestions(keyword, 'end', seq);
      }, SEARCH_DEBOUNCE_MS);
    },

    async fetchSuggestions(keyword, type, seq) {
      try {
        const suggestions = await searchAmapSuggestions(keyword);

        if (type === 'start') {
          if (seq !== this.startSearchSeq) {
            return;
          }
          this.startSuggestions = suggestions;
        } else {
          if (seq !== this.endSearchSeq) {
            return;
          }
          this.endSuggestions = suggestions;
        }
      } catch (error) {
        console.error('获取位置建议失败:', error);

        if (type === 'start' && seq === this.startSearchSeq) {
          this.startSuggestions = [];
        } else if (type === 'end' && seq === this.endSearchSeq) {
          this.endSuggestions = [];
        }
      }
    },

    selectStartLocation(suggestion) {
      const [gcjLng, gcjLat] = suggestion.location.split(',').map(Number);
      const wgsCoords = this.gcj02ToWGS84(gcjLat, gcjLng);
      this.startSearchSeq++;
      this.setStartPoint(wgsCoords);
      this.startSearch = suggestion.name;
      this.startSuggestions = [];
      this.map?.flyTo([wgsCoords.lat, wgsCoords.lng], Math.max(this.map.getZoom(), 15), {duration: 0.5});
    },

    selectEndLocation(suggestion) {
      const [gcjLng, gcjLat] = suggestion.location.split(',').map(Number);
      const wgsCoords = this.gcj02ToWGS84(gcjLat, gcjLng);
      this.endSearchSeq++;
      this.setEndPoint(wgsCoords);
      this.endSearch = suggestion.name;
      this.endSuggestions = [];
      this.map?.flyTo([wgsCoords.lat, wgsCoords.lng], Math.max(this.map.getZoom(), 15), {duration: 0.5});
    },

    clearStartPoint() {
      this.startSearchSeq++;
      this.startSearch = '';
      this.startSuggestions = [];
      if (this.startMarker) {
        this.map.removeLayer(this.startMarker);
        this.startMarker = null;
      }
      this.startPoint = null;
      this.clearRoute();
    },

    clearEndPoint() {
      this.endSearchSeq++;
      this.endSearch = '';
      this.endSuggestions = [];
      if (this.endMarker) {
        this.map.removeLayer(this.endMarker);
        this.endMarker = null;
      }
      this.endPoint = null;
      this.clearRoute();
    },

    swapPoints() {
      if (this.loading) {
        return;
      }
      const prevStart = this.startPoint;
      const prevEnd = this.endPoint;
      const prevStartSearch = this.startSearch;
      const prevEndSearch = this.endSearch;
      const hadRoute = Boolean(this.routeInfo);

      this.startSearch = prevEndSearch;
      this.endSearch = prevStartSearch;
      this.startSuggestions = [];
      this.endSuggestions = [];

      if (this.startMarker) {
        this.map.removeLayer(this.startMarker);
        this.startMarker = null;
      }
      if (this.endMarker) {
        this.map.removeLayer(this.endMarker);
        this.endMarker = null;
      }
      this.startPoint = null;
      this.endPoint = null;

      if (prevEnd) {
        this.setStartPoint(prevEnd);
      }
      if (prevStart) {
        this.setEndPoint(prevStart);
      }

      if (hadRoute && this.startPoint && this.endPoint) {
        this.findShortestPath();
      } else {
        this.clearRoute();
      }
    },

    setRouteMode(mode) {
      if (this.routeMode === mode || this.loading) {
        return;
      }
      this.routeMode = mode;
      if (this.startPoint && this.endPoint && this.routeInfo) {
        this.findShortestPath();
      }
    },

    handleMapClick(e) {
      this.closeSuggestions();
      const latlng = e.latlng;

      if (!this.startPoint) {
        this.setStartPoint(latlng);
      } else if (!this.endPoint) {
        this.setEndPoint(latlng);
      } else {
        // 已有起终点时再次点击，直接更新终点便于快速探索
        this.setEndPoint(latlng);
        this.endSearch = '';
      }
    },

    createEndpointIcon(type, label) {
      return L.divIcon({
        className: 'endpoint-icon-wrapper',
        html: `<div class="endpoint-pin pin-${type}"><span>${label}</span></div>`,
        iconSize: [54, 34],
        iconAnchor: [27, 34]
      });
    },

    setStartPoint(latlng) {
      this.startPoint = {lat: latlng.lat, lng: latlng.lng};
      if (this.startMarker) {
        this.map.removeLayer(this.startMarker);
      }
      this.startMarker = L.marker([latlng.lat, latlng.lng], {
        icon: this.createEndpointIcon('start', '起点'),
        zIndexOffset: 500
      }).addTo(this.map);
    },

    setEndPoint(latlng) {
      this.endPoint = {lat: latlng.lat, lng: latlng.lng};
      if (this.endMarker) {
        this.map.removeLayer(this.endMarker);
      }
      this.endMarker = L.marker([latlng.lat, latlng.lng], {
        icon: this.createEndpointIcon('end', '终点'),
        zIndexOffset: 500
      }).addTo(this.map);
    },

    async findShortestPath() {
      if (!this.startPoint || !this.endPoint || this.loading) {
        return;
      }

      this.loading = true;
      try {
        const response = await api.post('/find_path', {
          startLat: this.startPoint.lat,
          startLon: this.startPoint.lng,
          endLat: this.endPoint.lat,
          endLon: this.endPoint.lng,
          mode: this.routeMode
        });

        if (response.data.success) {
          this.clearRoute();
          this.drawRoute(response.data);
          this.routeInfo = response.data;
          this.routeDrawerCollapsed = false;
        } else {
          this.showToast('当前起终点之间未找到可通行的道路路径', 'warning');
        }
      } catch (error) {
        console.error('查找路径失败:', error);
        this.showToast('路径规划请求失败，请检查后端服务状态', 'error');
      } finally {
        this.loading = false;
      }
    },

    fitRouteBounds() {
      if (!this.map || !this.pathLayer) {
        return;
      }
      const isDesktop = window.innerWidth > 768;
      this.map.fitBounds(this.pathLayer.getBounds(), {
        paddingTopLeft: isDesktop ? [400, 60] : [40, 60],
        paddingBottomRight: isDesktop ? [400, 90] : [40, 120]
      });
    },

    drawRoute(routeData) {
      const coordinates = routeData.coordinates.map(coord => [coord.lat, coord.lng]);

      // 双层描边路径线（深蓝外框 + 亮蓝内芯），高对比度且具备现代导航质感
      this.pathOutlineLayer = L.polyline(coordinates, {
        color: '#1d4ed8',
        weight: 9,
        opacity: 0.9,
        lineCap: 'round',
        lineJoin: 'round'
      }).addTo(this.map);

      this.pathLayer = L.polyline(coordinates, {
        color: '#3b82f6',
        weight: 5,
        opacity: 1,
        lineCap: 'round',
        lineJoin: 'round'
      }).addTo(this.map);

      routeData.steps.forEach((step, index) => {
        if (step.instruction) {
          const marker = L.marker([step.lat, step.lng], {
            icon: L.divIcon({
              className: 'step-icon-wrapper',
              html: `<div class="step-dot">${index + 1}</div>`,
              iconSize: [24, 24],
              iconAnchor: [12, 12]
            })
          })
              .bindPopup(this.createStepPopup(step, index), {
                className: 'modern-leaflet-popup',
                offset: [0, -8]
              })
              .on('click', () => {
                this.activeStepIndex = index;
              })
              .addTo(this.map);

          this.navigationMarkers.push(marker);
        }
      });

      this.fitRouteBounds();
    },

    focusStep(index) {
      if (!this.routeInfo || !this.routeInfo.steps[index]) {
        return;
      }
      const step = this.routeInfo.steps[index];
      this.activeStepIndex = index;
      this.map?.flyTo([step.lat, step.lng], Math.max(this.map.getZoom(), 16), {
        duration: 0.5
      });
      const marker = this.navigationMarkers[index];
      if (marker) {
        marker.openPopup();
      }
    },

    createStepPopup(step, index) {
      const popup = document.createElement('div');
      popup.className = 'step-popup';

      const header = document.createElement('div');
      header.className = 'popup-header';

      const badge = document.createElement('span');
      badge.className = 'popup-badge';
      badge.textContent = `第 ${index + 1} 步`;
      header.appendChild(badge);

      if (step.roadName) {
        const road = document.createElement('span');
        road.className = 'popup-road';
        road.textContent = step.roadName;
        header.appendChild(road);
      }

      const instruction = document.createElement('div');
      instruction.className = 'popup-instruction';
      instruction.textContent = step.instruction;

      const metrics = document.createElement('div');
      metrics.className = 'popup-metrics';
      metrics.textContent = `${this.formatDistance(step.distance)} · 约 ${this.formatStepDuration(step.duration)}`;

      popup.appendChild(header);
      popup.appendChild(instruction);
      popup.appendChild(metrics);
      return popup;
    },

    clearRoute() {
      if (this.pathOutlineLayer) {
        this.map.removeLayer(this.pathOutlineLayer);
        this.pathOutlineLayer = null;
      }
      if (this.pathLayer) {
        this.map.removeLayer(this.pathLayer);
        this.pathLayer = null;
      }
      this.navigationMarkers.forEach(marker => {
        this.map.removeLayer(marker);
      });
      this.navigationMarkers = [];
      this.routeInfo = null;
      this.activeStepIndex = null;
    },

    resetPoints() {
      this.clearSearchTimers();
      this.startSearchSeq++;
      this.endSearchSeq++;
      if (this.startMarker) {
        this.map.removeLayer(this.startMarker);
      }
      if (this.endMarker) {
        this.map.removeLayer(this.endMarker);
      }
      this.clearRoute();
      this.startPoint = null;
      this.endPoint = null;
      this.startMarker = null;
      this.endMarker = null;
      this.startSearch = '';
      this.endSearch = '';
      this.startSuggestions = [];
      this.endSuggestions = [];
    },

    getStepIconType(instruction = '') {
      if (instruction.includes('掉头')) {
        return 'uturn';
      }
      if (instruction.includes('左')) {
        return 'left';
      }
      if (instruction.includes('右')) {
        return 'right';
      }
      if (instruction.includes('到达目的地')) {
        return 'arrive';
      }
      return 'straight';
    },

    getStepBadgeClass(instruction = '', index = 0) {
      if (instruction.includes('到达目的地')) {
        return 'badge-arrive';
      }
      if (index === 0) {
        return 'badge-start';
      }
      if (instruction.includes('掉头')) {
        return 'badge-uturn';
      }
      return 'badge-turn';
    },

    formatCoordinate(point) {
      return `${point.lat.toFixed(5)}, ${point.lng.toFixed(5)}`;
    },

    formatDistance(meters) {
      if (!Number.isFinite(meters) || meters < 0) {
        return '0 米';
      }
      if (meters < 1000) {
        return `${Math.round(meters)} 米`;
      }
      return `${(meters / 1000).toFixed(2)} 公里`;
    },

    formatDuration(seconds) {
      if (!Number.isFinite(seconds) || seconds <= 0) {
        return '< 1 分钟';
      }
      const totalMinutes = Math.round(seconds / 60);
      if (totalMinutes < 1) {
        return '< 1 分钟';
      }
      if (totalMinutes < 60) {
        return `${totalMinutes} 分钟`;
      }
      const hours = Math.floor(totalMinutes / 60);
      const mins = totalMinutes % 60;
      return mins > 0 ? `${hours} 小时 ${mins} 分钟` : `${hours} 小时`;
    },

    formatStepDuration(seconds) {
      if (!Number.isFinite(seconds) || seconds <= 0) {
        return '0 秒';
      }
      const rounded = Math.round(seconds);
      if (rounded < 60) {
        return `${rounded} 秒`;
      }
      const mins = Math.floor(rounded / 60);
      const secs = rounded % 60;
      return secs > 0 ? `${mins} 分 ${secs} 秒` : `${mins} 分钟`;
    },

    resizeMap() {
      this.$nextTick(() => {
        this.map?.invalidateSize();
      });
    }
  }
};
</script>

<style>
.map-shell {
  position: relative;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: #e9eef5;
}

.map-canvas {
  width: 100%;
  height: 100%;
  z-index: 1;
}

/* 轻微柔化标准 OSM 瓦片的高饱和度，使导航路线更清晰突出 */
.map-canvas.osm-refined .leaflet-tile-pane {
  filter: saturate(0.84) contrast(1.02);
}

/* ===== 顶部 Toast 通知 ===== */
.toast-banner {
  position: absolute;
  top: 18px;
  left: 50%;
  transform: translateX(-50%);
  z-index: 1200;
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 10px 16px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.9);
  backdrop-filter: blur(12px);
  color: #f8fafc;
  font-size: 13px;
  font-weight: 500;
  box-shadow: 0 12px 30px rgba(15, 23, 42, 0.22);
  max-width: min(460px, calc(100% - 32px));
}

.toast-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #38bdf8;
}

.toast-warning .toast-dot {
  background: #fbbf24;
}

.toast-error .toast-dot {
  background: #f87171;
}

.toast-close {
  border: none;
  background: transparent;
  color: rgba(248, 250, 252, 0.7);
  font-size: 16px;
  line-height: 1;
  cursor: pointer;
  padding: 0 2px;
}

.toast-close:hover {
  color: #ffffff;
}

.toast-fade-enter-active,
.toast-fade-leave-active {
  transition: opacity 0.22s ease, transform 0.22s ease;
}

.toast-fade-enter-from,
.toast-fade-leave-to {
  opacity: 0;
  transform: translate(-50%, -10px);
}

/* ===== 左侧玻璃拟态导航卡片 ===== */
.nav-card {
  position: absolute;
  top: 16px;
  left: 16px;
  z-index: 1000;
  width: 360px;
  padding: 16px;
  border-radius: 18px;
  background: rgba(255, 255, 255, 0.92);
  backdrop-filter: blur(18px);
  -webkit-backdrop-filter: blur(18px);
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow:
    0 16px 36px rgba(15, 23, 42, 0.12),
    0 2px 8px rgba(15, 23, 42, 0.05);
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.card-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.brand-group {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
}

.brand-icon {
  width: 36px;
  height: 36px;
  border-radius: 11px;
  background: linear-gradient(135deg, #2563eb 0%, #3b82f6 100%);
  color: #ffffff;
  display: flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  box-shadow: 0 6px 14px rgba(37, 99, 235, 0.28);
}

.brand-icon svg {
  width: 18px;
  height: 18px;
}

.brand-title {
  font-size: 15px;
  font-weight: 700;
  color: #0f172a;
  letter-spacing: -0.01em;
  line-height: 1.25;
}

.brand-subtitle {
  font-size: 11px;
  color: #64748b;
  margin-top: 1px;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 9px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
  flex-shrink: 0;
}

.status-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
}

.status-ready {
  background: #ecfdf5;
  color: #047857;
}

.status-ready .status-dot {
  background: #10b981;
}

.status-loading {
  background: #eff6ff;
  color: #1d4ed8;
}

.status-loading .status-dot {
  background: #3b82f6;
  animation: pulse-dot 1.2s ease-in-out infinite;
}

.status-error {
  background: #fef2f2;
  color: #b91c1c;
}

.status-error .status-dot {
  background: #ef4444;
}

/* 起终点连接输入框 */
.points-composer {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 6px 8px 6px 12px;
  border-radius: 14px;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  transition: border-color 0.2s, box-shadow 0.2s;
}

.points-composer:focus-within {
  border-color: #93c5fd;
  background: #ffffff;
  box-shadow: 0 0 0 3px rgba(59, 130, 246, 0.12);
}

.points-track {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 3px;
  padding: 6px 0;
  flex-shrink: 0;
}

.track-dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
}

.track-start {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.18);
}

.track-end {
  background: #ef4444;
  box-shadow: 0 0 0 3px rgba(239, 68, 68, 0.18);
}

.track-line {
  width: 2px;
  height: 22px;
  background-image: linear-gradient(to bottom, #cbd5e1 55%, transparent 55%);
  background-size: 2px 6px;
}

.points-inputs {
  flex: 1;
  min-width: 0;
  display: flex;
  flex-direction: column;
}

.input-row {
  position: relative;
  display: flex;
  align-items: center;
}

.point-input {
  width: 100%;
  border: none;
  background: transparent;
  padding: 8px 24px 8px 0;
  font-size: 13.5px;
  color: #0f172a;
  outline: none;
}

.point-input::placeholder {
  color: #94a3b8;
}

.input-divider {
  height: 1px;
  background: #e2e8f0;
}

.clear-btn {
  position: absolute;
  right: 0;
  width: 20px;
  height: 20px;
  border: none;
  border-radius: 50%;
  background: #e2e8f0;
  color: #475569;
  font-size: 13px;
  line-height: 1;
  display: flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  transition: background-color 0.15s, color 0.15s;
}

.clear-btn:hover {
  background: #cbd5e1;
  color: #0f172a;
}

.swap-btn {
  width: 32px;
  height: 32px;
  border: 1px solid #e2e8f0;
  border-radius: 10px;
  background: #ffffff;
  color: #475569;
  display: flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  flex-shrink: 0;
  transition: background-color 0.18s, color 0.18s, border-color 0.18s, transform 0.18s;
}

.swap-btn svg {
  width: 15px;
  height: 15px;
}

.swap-btn:hover:not(:disabled) {
  background: #eff6ff;
  border-color: #bfdbfe;
  color: #2563eb;
}

.swap-btn:active:not(:disabled) {
  transform: scale(0.94);
}

.swap-btn:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

/* 搜索下拉菜单 */
.suggestions-menu {
  position: absolute;
  top: calc(100% + 6px);
  left: -12px;
  right: -42px;
  background: #ffffff;
  border: 1px solid #e2e8f0;
  border-radius: 12px;
  box-shadow: 0 14px 32px rgba(15, 23, 42, 0.16);
  max-height: 220px;
  overflow-y: auto;
  z-index: 1050;
  padding: 4px;
}

.suggestion-item {
  width: 100%;
  border: none;
  background: transparent;
  padding: 9px 10px;
  border-radius: 8px;
  display: flex;
  align-items: center;
  gap: 8px;
  text-align: left;
  font-size: 13px;
  color: #1e293b;
  cursor: pointer;
  transition: background-color 0.15s;
}

.suggestion-item:hover {
  background: #f1f5f9;
}

.pin-icon {
  width: 14px;
  height: 14px;
  color: #64748b;
  flex-shrink: 0;
}

.suggestion-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

/* 路径策略分段控制器 */
.mode-segmented {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px;
  padding: 4px;
  border-radius: 12px;
  background: #f1f5f9;
}

.segment-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  padding: 7px 10px;
  border: none;
  border-radius: 9px;
  background: transparent;
  color: #475569;
  font-size: 13px;
  font-weight: 600;
  cursor: pointer;
  transition: background-color 0.18s, color 0.18s, box-shadow 0.18s;
}

.segment-btn.active {
  background: #ffffff;
  color: #2563eb;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.08);
}

.segment-btn:disabled {
  opacity: 0.6;
  cursor: not-allowed;
}

.segment-icon {
  width: 14px;
  height: 14px;
}

/* 坐标摘要胶囊 */
.coords-summary {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.coord-chip {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 10px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid #eef2f7;
  font-size: 12px;
}

.chip-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
}

.chip-start {
  background: #10b981;
}

.chip-end {
  background: #ef4444;
}

.chip-label {
  color: #64748b;
  font-weight: 600;
}

.chip-value {
  margin-left: auto;
  color: #334155;
  font-variant-numeric: tabular-nums;
  font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
  font-size: 11.5px;
}

/* 操作引导条 */
.guide-banner {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 9px 11px;
  border-radius: 10px;
  background: #eff6ff;
  border: 1px solid #dbeafe;
  color: #1e40af;
  font-size: 12.5px;
  line-height: 1.4;
}

.guide-pulse {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #2563eb;
  flex-shrink: 0;
  animation: pulse-dot 1.6s ease-in-out infinite;
}

/* 操作按钮行 */
.card-actions {
  display: flex;
  gap: 8px;
}

.btn-primary {
  flex: 1;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 7px;
  padding: 10px 14px;
  border: none;
  border-radius: 11px;
  background: linear-gradient(135deg, #2563eb 0%, #1d4ed8 100%);
  color: #ffffff;
  font-size: 13.5px;
  font-weight: 600;
  cursor: pointer;
  box-shadow: 0 6px 16px rgba(37, 99, 235, 0.28);
  transition: transform 0.16s, box-shadow 0.16s, opacity 0.16s;
}

.btn-primary:hover:not(:disabled) {
  transform: translateY(-1px);
  box-shadow: 0 8px 20px rgba(37, 99, 235, 0.34);
}

.btn-primary:active:not(:disabled) {
  transform: translateY(0);
}

.btn-primary:disabled {
  opacity: 0.45;
  cursor: not-allowed;
  box-shadow: none;
}

.btn-icon {
  width: 15px;
  height: 15px;
}

.btn-ghost {
  padding: 10px 14px;
  border: 1px solid #e2e8f0;
  border-radius: 11px;
  background: #ffffff;
  color: #475569;
  font-size: 13.5px;
  font-weight: 600;
  cursor: pointer;
  transition: background-color 0.16s, color 0.16s, border-color 0.16s;
}

.btn-ghost:hover:not(:disabled) {
  background: #f8fafc;
  color: #0f172a;
  border-color: #cbd5e1;
}

.btn-ghost:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.spinner {
  width: 14px;
  height: 14px;
  border-radius: 50%;
  border: 2px solid rgba(255, 255, 255, 0.35);
  border-top-color: #ffffff;
  animation: spin 0.7s linear infinite;
}

/* ===== 右侧路线详情抽屉 ===== */
.route-drawer {
  position: absolute;
  top: 16px;
  right: 16px;
  z-index: 1000;
  width: 360px;
  max-height: calc(100% - 104px);
  padding: 16px;
  border-radius: 18px;
  background: rgba(255, 255, 255, 0.94);
  backdrop-filter: blur(18px);
  -webkit-backdrop-filter: blur(18px);
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow:
    0 16px 36px rgba(15, 23, 42, 0.12),
    0 2px 8px rgba(15, 23, 42, 0.05);
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.drawer-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
}

.drawer-title-row {
  display: flex;
  align-items: center;
  gap: 8px;
}

.drawer-title-row h2 {
  font-size: 15px;
  font-weight: 700;
  color: #0f172a;
}

.mode-badge {
  padding: 3px 8px;
  border-radius: 999px;
  background: #eff6ff;
  color: #2563eb;
  font-size: 11px;
  font-weight: 600;
}

.icon-circle-btn {
  width: 28px;
  height: 28px;
  border: 1px solid #e2e8f0;
  border-radius: 8px;
  background: #ffffff;
  color: #475569;
  display: flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  transition: background-color 0.15s, color 0.15s;
}

.icon-circle-btn:hover {
  background: #f1f5f9;
  color: #0f172a;
}

.chevron-icon {
  width: 16px;
  height: 16px;
  transition: transform 0.2s ease;
}

.chevron-icon.rotated {
  transform: rotate(180deg);
}

/* KPI 指标卡片 */
.kpi-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.kpi-card {
  padding: 11px 12px;
  border-radius: 12px;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.kpi-primary {
  background: linear-gradient(135deg, #eff6ff 0%, #f8fafc 100%);
  border-color: #bfdbfe;
}

.kpi-label {
  font-size: 11.5px;
  color: #64748b;
  font-weight: 500;
}

.kpi-value {
  font-size: 18px;
  font-weight: 700;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.02em;
}

.kpi-primary .kpi-value {
  color: #1d4ed8;
}

/* 分步导航列表 */
.steps-section {
  display: flex;
  flex-direction: column;
  min-height: 0;
  flex: 1;
}

.steps-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
  font-weight: 600;
  color: #475569;
  margin-bottom: 8px;
}

.steps-count {
  font-weight: 500;
  color: #94a3b8;
  font-size: 11.5px;
}

.steps-list {
  list-style: none;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding-right: 2px;
}

.steps-list::-webkit-scrollbar {
  width: 5px;
}

.steps-list::-webkit-scrollbar-thumb {
  background: #cbd5e1;
  border-radius: 999px;
}

.step-item {
  display: flex;
  align-items: flex-start;
  gap: 10px;
  padding: 9px 10px;
  border-radius: 12px;
  border: 1px solid transparent;
  background: #f8fafc;
  cursor: pointer;
  transition: background-color 0.16s, border-color 0.16s, transform 0.16s;
}

.step-item:hover {
  background: #f1f5f9;
  border-color: #e2e8f0;
}

.step-item.active {
  background: #eff6ff;
  border-color: #93c5fd;
}

.step-icon-badge {
  width: 28px;
  height: 28px;
  border-radius: 9px;
  display: flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  margin-top: 1px;
}

.step-icon-badge svg {
  width: 15px;
  height: 15px;
}

.badge-start {
  background: #d1fae5;
  color: #059669;
}

.badge-turn {
  background: #dbeafe;
  color: #2563eb;
}

.badge-uturn {
  background: #fef3c7;
  color: #d97706;
}

.badge-arrive {
  background: #fee2e2;
  color: #dc2626;
}

.step-body {
  flex: 1;
  min-width: 0;
}

.step-instruction {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  line-height: 1.4;
}

.step-meta {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px;
  margin-top: 4px;
  font-size: 11.5px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.meta-sep {
  color: #cbd5e1;
}

.road-tag {
  padding: 1px 6px;
  border-radius: 6px;
  background: #e2e8f0;
  color: #334155;
  font-size: 11px;
  max-width: 120px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.step-index {
  font-size: 11px;
  font-weight: 700;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
  padding-top: 3px;
}

.step-item.active .step-index {
  color: #2563eb;
}

.drawer-slide-enter-active,
.drawer-slide-leave-active {
  transition: opacity 0.24s ease, transform 0.24s ease;
}

.drawer-slide-enter-from,
.drawer-slide-leave-to {
  opacity: 0;
  transform: translateX(18px);
}

/* ===== 右下角地图工具栏 ===== */
.map-toolbar {
  position: absolute;
  right: 16px;
  bottom: 18px;
  z-index: 990;
  display: flex;
  align-items: center;
  gap: 8px;
}

.toolbar-group {
  display: flex;
  align-items: center;
  padding: 4px;
  border-radius: 12px;
  background: rgba(255, 255, 255, 0.92);
  backdrop-filter: blur(14px);
  -webkit-backdrop-filter: blur(14px);
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow: 0 8px 22px rgba(15, 23, 42, 0.1);
}

.tool-pill {
  border: none;
  background: transparent;
  padding: 6px 10px;
  border-radius: 8px;
  font-size: 12px;
  font-weight: 600;
  color: #475569;
  cursor: pointer;
  transition: background-color 0.16s, color 0.16s;
}

.tool-pill:hover {
  color: #0f172a;
}

.tool-pill.active {
  background: #2563eb;
  color: #ffffff;
}

.tool-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  border: none;
  background: transparent;
  padding: 6px 9px;
  border-radius: 8px;
  font-size: 12px;
  font-weight: 600;
  color: #475569;
  cursor: pointer;
  transition: background-color 0.16s, color 0.16s;
}

.tool-btn svg {
  width: 15px;
  height: 15px;
}

.tool-btn:hover {
  background: #f1f5f9;
  color: #0f172a;
}

.tool-btn.active {
  background: #eff6ff;
  color: #2563eb;
}

.zoom-group {
  padding: 2px;
}

.zoom-btn {
  width: 30px;
  height: 30px;
  border: none;
  background: transparent;
  border-radius: 8px;
  font-size: 17px;
  font-weight: 600;
  color: #334155;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: center;
  transition: background-color 0.15s, color 0.15s;
}

.zoom-btn:hover {
  background: #f1f5f9;
  color: #0f172a;
}

.zoom-divider {
  width: 1px;
  height: 16px;
  background: #e2e8f0;
}

/* ===== 左下角轻量化版权微标 ===== */
.brand-watermark {
  position: absolute;
  left: 16px;
  bottom: 18px;
  z-index: 950;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 5px 11px;
  border-radius: 999px;
  background: rgba(255, 255, 255, 0.82);
  backdrop-filter: blur(10px);
  border: 1px solid rgba(15, 23, 42, 0.06);
  color: #64748b;
  font-size: 11px;
  font-weight: 500;
  pointer-events: none;
}

.watermark-sep {
  color: #cbd5e1;
}

/* ===== 地图自定义标记与弹窗 ===== */
.endpoint-icon-wrapper,
.step-icon-wrapper {
  background: transparent;
  border: none;
}

.endpoint-pin {
  position: relative;
  width: 54px;
  height: 28px;
  border-radius: 999px;
  color: #ffffff;
  font-size: 12px;
  font-weight: 700;
  display: flex;
  align-items: center;
  justify-content: center;
  letter-spacing: 0.04em;
  box-shadow: 0 6px 16px rgba(15, 23, 42, 0.25);
  border: 2px solid #ffffff;
}

.endpoint-pin::after {
  content: '';
  position: absolute;
  bottom: -6px;
  left: 50%;
  transform: translateX(-50%);
  width: 0;
  height: 0;
  border-left: 6px solid transparent;
  border-right: 6px solid transparent;
}

.pin-start {
  background: linear-gradient(135deg, #10b981 0%, #059669 100%);
}

.pin-start::after {
  border-top: 6px solid #059669;
}

.pin-end {
  background: linear-gradient(135deg, #f43f5e 0%, #e11d48 100%);
}

.pin-end::after {
  border-top: 6px solid #e11d48;
}

.step-dot {
  width: 24px;
  height: 24px;
  border-radius: 50%;
  background: #ffffff;
  color: #1d4ed8;
  border: 2.5px solid #2563eb;
  font-size: 11px;
  font-weight: 700;
  font-variant-numeric: tabular-nums;
  display: flex;
  align-items: center;
  justify-content: center;
  box-shadow: 0 3px 10px rgba(37, 99, 235, 0.28);
  transition: transform 0.15s ease, background-color 0.15s ease, color 0.15s ease;
}

.step-dot:hover {
  transform: scale(1.14);
  background: #2563eb;
  color: #ffffff;
}

.modern-leaflet-popup .leaflet-popup-content-wrapper {
  border-radius: 14px;
  padding: 2px;
  box-shadow: 0 12px 28px rgba(15, 23, 42, 0.18);
  border: 1px solid rgba(15, 23, 42, 0.06);
}

.modern-leaflet-popup .leaflet-popup-content {
  margin: 10px 12px;
}

.step-popup {
  min-width: 180px;
}

.popup-header {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-bottom: 5px;
}

.popup-badge {
  padding: 2px 7px;
  border-radius: 999px;
  background: #eff6ff;
  color: #2563eb;
  font-size: 11px;
  font-weight: 700;
}

.popup-road {
  font-size: 11px;
  color: #64748b;
  font-weight: 500;
}

.popup-instruction {
  font-size: 13.5px;
  font-weight: 700;
  color: #0f172a;
  line-height: 1.4;
}

.popup-metrics {
  margin-top: 4px;
  font-size: 12px;
  color: #475569;
  font-variant-numeric: tabular-nums;
}

@keyframes pulse-dot {
  0%,
  100% {
    opacity: 1;
    transform: scale(1);
  }
  50% {
    opacity: 0.45;
    transform: scale(0.82);
  }
}

@keyframes spin {
  to {
    transform: rotate(360deg);
  }
}

/* ===== 响应式移动端适配 ===== */
@media (max-width: 768px) {
  .nav-card {
    top: 10px;
    left: 10px;
    right: 10px;
    width: auto;
    padding: 12px;
    border-radius: 16px;
  }

  .route-drawer {
    top: auto;
    left: 10px;
    right: 10px;
    bottom: 10px;
    width: auto;
    max-height: 46vh;
    border-radius: 18px;
  }

  .map-toolbar {
    right: 10px;
    bottom: 14px;
    flex-direction: column;
    align-items: flex-end;
  }

  .style-switcher {
    display: none;
  }

  .brand-watermark {
    display: none;
  }
}
</style>
