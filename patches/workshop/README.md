# 本项目使用的 workshop 源码改动

Robotnik workshop 的本地基线为 `9ef92fb7e652293c9c66a713c4d937700023ea96`。本目录保留两个上游子模块的本地修改。`bash robotnik.sh fetch` 和 `bash robotnik.sh build` 现会自动检查并应用缺失的补丁，已应用的补丁会跳过。手动恢复同一版本的 workshop 和子模块、且尚未应用补丁时，才需要在本项目根目录执行下列命令。

```bash
git -C src/workshop/src/rbwatcher_behaviors apply "$PWD/patches/workshop/rbwatcher_behaviors.patch"
git -C src/workshop/src/simple_person_detector apply "$PWD/patches/workshop/simple_person_detector.patch"
```

行为树子模块基线为 `ba4eacd16ee6ab58391c47edd60328205c512ec8`，行人检测子模块基线为 `60cda16d5e5c1e1a9279e2b16e67f686b16a2001`。
