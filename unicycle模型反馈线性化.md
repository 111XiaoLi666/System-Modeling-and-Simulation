# unicycle 模型反馈线性化

来源：`unicycle-linearization1.pdf`

---

## 文档主旨

这份材料讨论了 unicycle（独轮车/差速小车常见简化模型）的两种反馈线性化方法：

1. 将系统转化为**双积分器模型**
2. 将系统转化为**单积分器模型**

核心思想是：不直接硬控原始非线性模型，而是通过恰当的状态变量或观测点变换，把它改写成更容易设计控制律的线性形式。

---

## 1. 双积分器情形

### 1.1 原始模型

unicycle 模型写为

$$
\dot x = v\cos\theta
$$

$$
\dot y = v\sin\theta
$$

$$
\dot v = a
$$

$$
\dot\theta = w
$$

其中：

- $p = [x,y]^T$ 为位置
- $v$ 为线速度
- $\theta$ 为航向角
- $a,w$ 为控制输入

令航向单位向量

$$
h = \begin{bmatrix}\cos\theta\\ \sin\theta\end{bmatrix}
$$

则位置动力学可写为

$$
\dot p = vh
$$

---

### 1.2 推导加速度表达式

对 $\dot p = vh$ 求导：

$$
\ddot p = \dot v h + v\dot h
$$

又因为 $\dot v = a$，并记

$$
h^\perp = \begin{bmatrix}-\sin\theta\\ \cos\theta\end{bmatrix}
$$

则

$$
\dot h = h^\perp w
$$

所以

$$
\ddot p = ah + vh^\perp w
$$

写成矩阵形式：

$$
\ddot p = [\,h \ \ vh^\perp\,]
\begin{bmatrix}
a\\
w
\end{bmatrix}
\triangleq f
$$

这里 $f$ 可以理解为小车在平面上的**等效加速度输入**。

---

### 1.3 反馈线性化结果

如果把 $f$ 当作新的控制输入来设计，那么只要矩阵 $[\,h \ \ vh^\perp\,]$ 可逆，就能由 $f$ 反推出原控制量 $a,w$：

$$
\begin{bmatrix}
a\\
w
\end{bmatrix}
=
[\,h \ \ vh^\perp\,]^{-1}f
$$

文中给出的结果可整理为

$$
a = h^T f
$$

$$
w = \frac{(h^\perp)^T f}{v}
$$

这说明：在满足条件时，位置 $p$ 的运动可以看成一个**双积分器**

$$
\ddot p = f
$$

---

### 1.4 直观理解

什么时候一个点能被看成双积分器？

答：**当它的加速度可以被任意指定时。**

对 unicycle 来说：

- 切向加速度来自 $a$
- 法向加速度来自转弯时的向心加速度

因此只有在 **$v \neq 0$** 时，侧向加速度才存在，系统才能真正表现为双积分器。

这一部分最关键的约束是：

- 若 $v = 0$，则无法产生侧向加速度
- 所以设计双积分器控制律时，需要保证线速度始终不为零

---

## 2. 单积分器情形

### 2.1 原始模型

此时采用的 unicycle 模型为

$$
\dot x = v\cos\theta
$$

$$
\dot y = v\sin\theta
$$

$$
\dot\theta = w
$$

输入为 $v,w$。这个模型对输入是非线性的。

---

### 2.2 引入偏移点

不要直接控制车体中心点 $P=[x,y]$，而是考虑车体前方（或某一方向）距离中心点 $r$ 的偏移点

$$
p_r = \begin{bmatrix}x_r\\y_r\end{bmatrix}
=
\begin{bmatrix}
x + r\cos\theta\\
y + r\sin\theta
\end{bmatrix}
= p + rh
$$

对应图示如下：

![偏移点单积分器示意图](assets/unicycle模型反馈线性化/single-integrator-offset-point.png)

---

### 2.3 偏移点速度

对偏移点坐标求导：

$$
\dot x_r = v\cos\theta - r\sin\theta\,w
$$

$$
\dot y_r = v\sin\theta + r\cos\theta\,w
$$

写成矩阵形式：

$$
\begin{bmatrix}
\dot x_r\\
\dot y_r
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta & -r\sin\theta\\
\sin\theta & r\cos\theta
\end{bmatrix}
\begin{bmatrix}
v\\
w
\end{bmatrix}
\triangleq f
$$

这里新的输入 $f$，实际上就是偏移点 $p_r$ 的速度。

因此偏移点满足

$$
\dot p_r = f
$$

这已经是标准的**单积分器模型**。

---

### 2.4 由新输入反求原输入

设计好偏移点速度 $f$ 后，可以反求 $v,w$：

$$
\begin{bmatrix}
v\\
w
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta & -r\sin\theta\\
\sin\theta & r\cos\theta
\end{bmatrix}^{-1} f
$$

文中将其进一步整理为

$$
v = h^T f
$$

$$
w = \frac{(h^\perp)^T f}{r}
$$

---

### 2.5 直观理解

什么时候一个点能被看成单积分器？

答：**当它的速度可以被任意指定时。**

虽然车体中心点不能横向滑动，受到非完整约束，但偏移点 $p_r$ 的速度却可以通过调整航向来间接实现，因此它可以被等效看作单积分器。

文中的控制思路可以概括为两步：

1. 先把偏移点当作单积分器，设计它的速度输入 $f$
2. 再根据 $f$ 反推出小车该取什么 $v,w$

---

## 3. 进一步的公式理解

由

$$
v = h^T f,\qquad
w = \frac{(h^\perp)^T f}{r}
$$

可得

$$
\dot p = hh^T f
$$

$$
\dot h = \frac{1}{r}(h^\perp)(h^\perp)^T f
$$

而又因为

$$
p_r = p + rh
$$

所以

$$
\dot p_r = \dot p + r\dot h
= hh^T f + (h^\perp)(h^\perp)^T f
= f
$$

这说明上述反馈线性化控制律，确实是在直接控制偏移点 $p_r$ 的速度。

---

## 4. 参数 $r$ 的含义

参数 $r$ 不只是几何偏移量，也体现了控制增益特性：

- 当 $r \to 0$ 时，$\frac{1}{r}$ 很大，航向角调整非常快
- 当 $r \to \infty$ 时，$\frac{1}{r}$ 很小，航向角调整会很慢

所以：

- 位置控制本身没有显式增益
- 航向调整速度与 $1/r$ 直接相关

---

## 5. 实际应用中的注意点

### 5.1 控制的是偏移点，不是中心点

这种反馈线性化严格来说控制的是 $p_r$，不是中心点 $p$。

因此：

- 当 $r$ 足够小时，$p$ 和 $p_r$ 很接近，可以近似认为控制了中心点
- 但严格意义上，两者并不完全相同

---

### 5.2 角速度可能过大

由

$$
w = \frac{(h^\perp)^T f}{r}
$$

可见当 $r$ 很小时，可能导致所需角速度很大。

这会带来实际问题：

- 执行器角速度可能饱和
- 一旦加入饱和，偏移点就不再是理想单积分器
- 饱和情形下的分析不再是简单的线性化问题

---

### 5.3 测量点必须与控制点一致

文中特别强调：

- 若控制的是偏移点，就最好测量偏移点的位置或相对位置信息
- 若实际测量的是中心点，但控制律按偏移点设计，那么本质上是一种近似

这时系统是否仍能收敛，要看具体闭环分析；不能简单直接照搬理想结论。

---

## 6. 总结

这份材料的核心结论可以记成下面两句话：

### 6.1 双积分器线性化

当线速度 $v \neq 0$ 时，unicycle 的平面位置加速度可以被等效指定，因此可把系统视为双积分器：

$$
\ddot p = f
$$

其中

$$
a = h^T f,\qquad
w = \frac{(h^\perp)^T f}{v}
$$

---

### 6.2 单积分器线性化

通过选择距离中心点 $r$ 的偏移点 $p_r = p + rh$，其速度可以被等效任意指定，因此可视为单积分器：

$$
\dot p_r = f
$$

对应控制律为

$$
v = h^T f,\qquad
w = \frac{(h^\perp)^T f}{r}
$$

---

## 7. 复习时可直接记忆的要点

- unicycle 中心点受非完整约束，不能直接横向运动
- 选取偏移点后，可以把偏移点看成单积分器
- 当 $v \neq 0$ 时，位置加速度可任意分配，可看成双积分器
- 双积分器方法的关键限制是不能让 $v=0$
- 单积分器方法的关键代价是实际控制的是偏移点，不是中心点
- $r$ 越小，航向调整越快，但角速度饱和风险越大
- 测量点和控制点不一致时，要谨慎分析闭环误差
