function c=localConfig(c,mode)
% local 只预演场地。check 与 robot 还需本机 ROS 连接配置。
file=fullfile(c.root,'config','robot.local.json');
assert(isfile(file),'本机配置缺失。请复制 config/robot.example.json 为 config/robot.local.json 并填写。');
cfg=jsondecode(fileread(file));
assert(isstruct(cfg) && isscalar(cfg),'配置必须为单个 JSON 对象。');
c=ddnav.validateConfig(c,cfg,mode);
end
