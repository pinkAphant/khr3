# Roads and World

`@khr3/roads` provides `roadFromPoints` and `growRoad` for fixed-width splines. Use `connectRoad` to join two spans with a varying width or bank. Its result is a `RoutedRoad`. The grade limit constrains the road's own elevation between its endpoints.

`@khr3/world` generates editable terrain separately. Its height array uses row-major vertex order. The two packages can be installed independently.

```ts
import { connectRoad } from "@khr3/roads";

const route = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 4, 100], [3, 4, 100]]);
const middle = route.at(route.length / 2);
```
