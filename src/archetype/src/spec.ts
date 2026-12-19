/** Domain-agnostic archetype identity and named dimensions. */
export interface ArchetypeSpec {
    id: string;
    label: string;
    dimensions: Record<string, number>;
}
