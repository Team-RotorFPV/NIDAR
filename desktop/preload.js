const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('desktop', {
  getConfig: () => ipcRenderer.invoke('desktop:get-config'),
  getStatus: () => ipcRenderer.invoke('desktop:get-status'),
  getLogs: () => ipcRenderer.invoke('desktop:get-logs'),
  listComPorts: () => ipcRenderer.invoke('desktop:list-com-ports'),
  checkExternalOllama: () => ipcRenderer.invoke('desktop:check-external-ollama'),
  pickYoloFile: () => ipcRenderer.invoke('desktop:pick-yolo-file'),
  pickConfigDir: () => ipcRenderer.invoke('desktop:pick-config-dir'),
  pickResumeFolder: () => ipcRenderer.invoke('desktop:pick-resume-folder'),
  launch: (config) => ipcRenderer.invoke('desktop:launch', config),
  reconfigure: () => ipcRenderer.invoke('desktop:reconfigure'),
  openLogsFolder: () => ipcRenderer.invoke('desktop:open-logs-folder'),
  onLog: (cb) => {
    const listener = (_event, entry) => cb(entry);
    ipcRenderer.on('desktop:log', listener);
    return () => ipcRenderer.removeListener('desktop:log', listener);
  },
  onPhase: (cb) => {
    const listener = (_event, phase) => cb(phase);
    ipcRenderer.on('desktop:phase', listener);
    return () => ipcRenderer.removeListener('desktop:phase', listener);
  },
});
