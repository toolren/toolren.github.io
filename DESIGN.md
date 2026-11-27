---
name: 博客
description: 安静、清晰的中文技术与机器人研究读本。
colors:
  accent-coral-light: '#F55555'
  accent-blue-light: '#0396FF'
  accent-rose-light: '#fb7287'
  accent-orchid-light: '#F072B6'
  accent-violet-light: '#9F44D3'
  accent-red-light: '#FF6666'
  accent-raspberry-light: '#F6416C'
  accent-turquoise-light: '#32CCBC'
  accent-teal-light: '#33A6B8'
  accent-gold-dark: '#FCCF31'
  accent-sky-dark: '#ABDCFF'
  accent-jade-dark: '#99D8CF'
  accent-lemon-dark: '#FFF886'
  accent-lavender-dark: '#E2B0FF'
  accent-mist-teal-dark: '#A1CCD1'
  accent-periwinkle-dark: '#838BC6'
  accent-aqua-dark: '#90F7EC'
  accent-mint-dark: '#79F1A4'
  surface-warm-light: '#fffff0'
  surface-charcoal-dark: '#1c1c1e'
  surface-muted-light: '#EEEEE0'
  surface-raised-dark: '#27272a'
  text-graphite-light: '#373a3c'
  text-white-dark: '#ffffff'
  text-muted-light: '#71717a'
  text-muted-dark: '#d1d5db'
  border-light: '#e4e4e7'
  border-dark: '#3f3f46'
typography:
  display:
    fontFamily: '"Noto Sans SC", "Source Han Sans SC", sans-serif'
    fontSize: '3rem'
    fontWeight: 700
    lineHeight: 1
  headline:
    fontFamily: '"Noto Sans SC", "Source Han Sans SC", sans-serif'
    fontSize: '1.875rem'
    fontWeight: 700
  title:
    fontFamily: '"Noto Sans SC", "Source Han Sans SC", sans-serif'
    fontSize: '1.5rem'
    fontWeight: 700
  body:
    fontFamily: '"Noto Sans SC", "Source Han Sans SC", sans-serif'
    fontSize: '1rem'
    fontWeight: 400
    lineHeight: 1.5
  label:
    fontFamily: '"Noto Sans SC", "Source Han Sans SC", sans-serif'
    fontSize: '0.875rem'
    fontWeight: 400
rounded:
  sm: '2px'
  md: '6px'
  lg: '8px'
  xl: '12px'
  2xl: '16px'
  pill: '9999px'
spacing:
  0.5: '2px'
  1: '4px'
  2: '8px'
  3: '12px'
  4: '16px'
  6: '24px'
  8: '32px'
  12: '48px'
components:
  floating-icon-button:
    backgroundColor: 'rgb(var(--color-bg-primary) / 0.5)'
    textColor: 'rgb(var(--color-text-primary))'
    rounded: '{rounded.pill}'
    size: '36px'
  tag-link:
    backgroundColor: 'rgb(var(--color-accent) / 0.1)'
    textColor: 'rgb(var(--color-text-primary))'
    rounded: '{rounded.lg}'
    padding: '8px 10px'
  desktop-navigation:
    backgroundColor: 'rgb(var(--color-bg-primary) / 0.5)'
    textColor: 'rgb(var(--color-text-primary))'
    rounded: '{rounded.pill}'
    padding: '4px 8px'
  article-list-item:
    textColor: 'rgb(var(--color-text-primary))'
    padding: '32px 0'
  digest-card:
    backgroundColor: 'rgb(var(--color-bg-secondary))'
    textColor: 'rgb(var(--color-text-primary))'
    rounded: '{rounded.2xl}'
    padding: '20px'
  theme-switch:
    backgroundColor: 'rgb(var(--color-bg-primary))'
    textColor: 'rgb(var(--color-text-primary))'
    rounded: '{rounded.pill}'
    size: '32px'
---

# Design System: 博客

## Overview

**Creative North Star: "安静的研究读本"**

清晰、亲和、专注；视觉保持轻盈，让文章和研究内容成为主角。页面以中文阅读为主，使用易读的无衬线字形、宽松的正文节奏和低对比的中性色面。明暗主题共享同一层级，强调色在既有色组中轮换，为导航、链接和状态提供轻量标记。

表面以色面和细边界区分，少数悬浮导航与工具控件使用柔和阴影、半透明背景和模糊。组件轮廓偏圆润，动效服务于状态反馈，不取代内容层级。

**Key Characteristics:**

- 安静、可读、内容优先
- 暖中性色基底与多色轮换强调色
- 圆润表面、克制的浮层与轻微状态动效

## Colors

暖白和炭灰提供明暗主题的阅读底色；随机轮换的高辨识度强调色负责标记链接、选中态与交互反馈。根背景会由当前强调色与中性色混合生成，因此不是固定色值。

### Primary

- **珊瑚红** (`accent-coral-light`): 浅色主题强调色组中的一项。
- **明亮蓝** (`accent-blue-light`): 用于轮换强调和链接反馈。
- **玫瑰粉** (`accent-rose-light`): 用于轮换强调和链接反馈。
- **兰花粉** (`accent-orchid-light`): 用于轮换强调和链接反馈。
- **紫罗兰** (`accent-violet-light`): 用于轮换强调和链接反馈。
- **柔红** (`accent-red-light`): 用于轮换强调和链接反馈。
- **覆盆子红** (`accent-raspberry-light`): 用于轮换强调和链接反馈。
- **亮青绿** (`accent-turquoise-light`): 用于轮换强调和链接反馈。
- **蓝绿色** (`accent-teal-light`): 用于轮换强调和链接反馈。
- **金黄** (`accent-gold-dark`): 深色主题对应强调色组中的一项。
- **天蓝** (`accent-sky-dark`): 深色主题对应强调色组中的一项。
- **玉青** (`accent-jade-dark`): 深色主题对应强调色组中的一项。
- **柠檬黄** (`accent-lemon-dark`): 深色主题对应强调色组中的一项。
- **淡紫** (`accent-lavender-dark`): 深色主题对应强调色组中的一项。
- **雾青** (`accent-mist-teal-dark`): 深色主题对应强调色组中的一项。
- **长春花蓝** (`accent-periwinkle-dark`): 深色主题对应强调色组中的一项。
- **浅水青** (`accent-aqua-dark`): 深色主题对应强调色组中的一项。
- **薄荷绿** (`accent-mint-dark`): 深色主题对应强调色组中的一项。

### Neutral

- **暖白纸面** (`surface-warm-light`): 浅色主题主内容表面。
- **炭灰底色** (`surface-charcoal-dark`): 深色主题主内容表面。
- **暖灰表面** (`surface-muted-light`): 浅色主题卡片和次级表面。
- **抬升炭灰** (`surface-raised-dark`): 深色主题卡片和次级表面。
- **石墨文字** (`text-graphite-light`): 浅色主题主要文字。
- **白色文字** (`text-white-dark`): 深色主题主要文字。
- **柔灰文字** (`text-muted-light` / `text-muted-dark`): 次要文字和说明。
- **浅灰边界** (`border-light` / `border-dark`): 卡片、导航和分隔边界。

### Named Rules

**The Rotating Accent Rule.** 强调色由配置中的配对色组随机选择；记录与扩展时保留多色轮换，不把系统缩写成一个固定品牌色。

## Typography

**Display Font:** `"Noto Sans SC", "Source Han Sans SC", sans-serif`  
**Body Font:** `"Noto Sans SC", "Source Han Sans SC", sans-serif`  
**Label/Mono Font:** `"JetBrains Mono", "Fira Code", Consolas, monospace` for code and date-like metadata where explicitly applied.

**Character:** 中文无衬线字体承担标题与正文，代码和少量元信息可使用等宽字体。通过字重和字号形成清楚层级，不依赖装饰性字体。

### Hierarchy

- **Display** (700, `3rem`, line-height 1): 大型首页或专题页标题。
- **Headline** (700, `1.875rem`): 页面标题和主要内容标题。
- **Title** (700, `1.5rem`): 文章列表标题与卡片标题。
- **Body** (400, `1rem`, line-height 1.5): 默认阅读正文。
- **Label** (400, `0.875rem`): 导航、次级信息和小型交互文案。
- **Code** (`0.875rem`, monospace): 代码块使用独立等宽字族和紧凑层级。

### Named Rules

**The Reading Hierarchy Rule.** 标题用字号与字重区分层级；正文保持易读，元信息退为次要色，不与文章标题争夺注意力。

## Layout

顶部导航固定在视口上缘，整体高 `64px`；桌面导航内容使用约 `1100px` 最大宽度，首页主视觉可扩展至 `1300px`。内容页按阅读任务收窄，现有专题索引约 `960px`、专题详情约 `1120px`。阅读正文采用单列，详情目录在宽屏时停靠侧栏；窄屏导航切换为抽屉，目录回到正文流。

常用间距遵循 Tailwind 的 `4px` 基数：`8px`、`16px`、`24px`、`32px` 和 `48px` 用于控件内部、卡片、段落组与章节分隔。断点沿用 Tailwind 默认 `sm 640px`、`md 768px`、`lg 1024px`；内容网格在中大屏展开，窄屏堆叠。

## Elevation & Depth

页面主体以暖/暗色面与细边界分层，默认保持平面。固定导航、搜索按钮、移动端菜单按钮和返回顶部控件使用低存在感阴影；导航背景叠加半透明、饱和度增强和模糊，使其浮起但不压过正文。深度是少量悬浮控件的状态，不是每张内容卡片的默认装饰。

### Shadow Vocabulary

- **悬浮工具** (`shadow-lg shadow-zinc-800/5`): 搜索、菜单与返回顶部等小型固定控件。
- **主题滑块** (`shadow`): 明暗主题切换中的选中圆点。

### Named Rules

**The Flat-By-Default Rule.** 内容面使用色面与边界表达层次；阴影只留给确实悬浮的导航和工具。

## Shapes

组件从轻微圆角到胶囊形形成连续曲率：常见小控件使用 `6px`，卡片及标签使用 `8px`，图片容器使用 `12px`，专题卡片可到 `16px`；圆形图标按钮和导航使用胶囊轮廓。边界细而低对比，图像通常裁切为圆角矩形，头像为圆形。

## Components

组件圆润、轻透、亲和；强调色和微动效用于状态反馈，不抢阅读注意力。

### Buttons

- **Shape:** 圆形图标按钮 (`9999px`)；搜索和菜单按钮为 `36px`，返回顶部为 `40px`。
- **Primary:** 站点没有统一的大型主操作按钮样式；图标工具按钮采用半透明表面、细边界与轻阴影。
- **Hover / Focus:** 搜索和菜单由可访问名称标注；链接使用强调色状态。新增交互应保留清楚的键盘焦点状态。
- **Secondary / Ghost / Tertiary:** 不存在统一的全站按钮变体组，不要虚构。

### Chips

- **Style:** 标签链接使用强调色约 `10%` 透明度的底色，文字保持主要文字色，圆角 `8px`，内边距约 `10px 8px`。
- **State:** 悬停时强调底色增强并轻微放大；标签是导航链接，不是静态徽章。

### Cards / Containers

- **Corner Style:** 普通内容组偏轻；机器人周报卡片使用 `16px` 圆角。
- **Background:** 浅色模式使用次级暖灰表面，深色模式使用抬升炭灰表面。
- **Shadow Strategy:** 默认无阴影；以背景色和边界建立容器层次。
- **Border:** 使用低对比边界区分卡片与页面背景。
- **Internal Padding:** 现有专题卡片窄屏约 `20px`，宽屏约 `32px`；文章列表自身保持开放式间距。

### Navigation

- **Desktop:** 居中的胶囊导航，标签字号 `14px`，横向内边距 `16px`；活动项使用当前强调色、图标和细渐变下划线。
- **Floating state:** 半透明背景、背景模糊和轻柔阴影；页面滚动时可切换导航元信息。
- **Mobile:** 左侧抽屉菜单，宽 `260px` 且不超过视口宽度的 `80%`；使用遮罩和短促滑入动效。

### Theme Switch

- 三态单选组在浅色、跟随系统、深色之间切换；选中圆点在胶囊轨道内平移，不改变控件骨架。

### Article List Item

- 文章条目以标题、摘要和日期等元信息形成阅读顺序；封面缩略图靠右浮排。悬停强调阅读链接和背景，不使用重边框卡片化整个列表。

## Do's and Don'ts

### Do:

- **Do** 保留暖/暗两套表面和文字层级，确保明暗主题下正文均可读。
- **Do** 保持强调色轮换机制；使用强调色标记链接、活动导航和轻量交互状态。
- **Do** 让中文标题与正文承担主要层级，元信息保持次要。
- **Do** 将柔和阴影和背景模糊留给实际悬浮的导航与工具控件。
- **Do** 在窄屏把内容网格堆叠，并让目录和移动导航适配阅读流。

### Don't:

- **Don't** 把随机轮换的强调色系统收敛成单一固定品牌色。
- **Don't** 在普通内容卡片上普遍叠加阴影；当前系统主要依靠色面和边界分层。
- **Don't** 用装饰性字体、标签或动效盖过文章标题与正文。
